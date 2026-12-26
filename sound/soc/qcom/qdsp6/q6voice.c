// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6core.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6dsp-common.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define Q6VOICE_CAL_TABLE_OFFSET	0
#define Q6VOICE_CAL_DEVCFG_OFFSET	4096
#define Q6VOICE_CAL_DEVCFG_MAX		4096
#define Q6VOICE_CAL_PARAM_OFFSET	8192
#define Q6VOICE_CAL_PARAM_MAX		8192
#define Q6VOICE_CAL_BUF_SIZE		(16 * 1024)
#define Q6VOICE_CAL_MAP_SIZE		(12 * 1024)

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	void *cal_vaddr;
	dma_addr_t cal_dma_addr;
	phys_addr_t cal_dsp_addr;
	u32 mem_handle;
	bool devcfg_registered;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	unsigned int tx_channels;
	unsigned int rx_channels;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	unsigned int profile;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

static void q6voice_runtime_cleanup_cal(struct q6voice_path_runtime *rt)
{
	struct q6voice_session *mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = rt->sessions[Q6VOICE_SERVICE_CVP];

	if (rt->devcfg_registered && cvp) {
		q6cvp_deregister_dev_cfg(cvp);
		rt->devcfg_registered = false;
	}
	if (rt->mem_handle && mvm) {
		q6mvm_unmap_memory(mvm, rt->mem_handle);
		rt->mem_handle = 0;
	}
	if (rt->cal_vaddr) {
		q6dsp_dma_free(Q6VOICE_CAL_BUF_SIZE, rt->cal_vaddr,
			       rt->cal_dma_addr);
		rt->cal_vaddr = NULL;
	}
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_session *mvm, *cvp;
	struct q6core_cal_blob devcfg = {}, param = {};
	unsigned int profile = READ_ONCE(p->v->profile);
	u32 tx_topo = Q6CVP_TOPOLOGY_TX_SM_ECNS;
	u32 rx_topo = Q6CVP_TOPOLOGY_RX_DEFAULT;
	u16 tx_ch = p->tx_channels ? p->tx_channels : 1;
	u16 rx_ch = p->rx_channels ? p->rx_channels : 1;
	bool have_devcfg = false, have_param = false;
	int tx_port, rx_port, ret;
	bool mvm_created = false, cvp_created = false;

	/* Single-mic voice topologies reject 2-channel CVP device configuration. */
	if (profile >= Q6VOICE_PROFILE_HEADSET_SMIC)
		tx_ch = 1;

	dev_dbg(dev, "start path %d profile %u\n", p->type, profile);

	tx_port = q6afe_get_port_id(p->tx_port);
	if (tx_port < 0)
		return tx_port;

	rx_port = q6afe_get_port_id(p->rx_port);
	if (rx_port < 0)
		return rx_port;

	if (profile < Q6VOICE_PROFILE_DEFAULT) {
		ret = q6core_cal_get(Q6CAL_KIND_CVP_DEVCFG, profile, &devcfg);
		if (!ret) {
			have_devcfg = true;
			tx_topo = devcfg.topology_id;
			if (devcfg.aux_id)
				rx_topo = devcfg.aux_id;
		} else if (ret != -ENOENT && ret != -ENODEV) {
			dev_warn(dev, "CVP profile %u devcfg load failed: %d\n",
				 profile, ret);
		}

		ret = q6core_cal_get(Q6CAL_KIND_CVP_PARAM, profile, &param);
		if (!ret) {
			have_param = true;
			tx_topo = param.topology_id;
			rx_topo = param.aux_id;
		} else if (ret != -ENOENT && ret != -ENODEV) {
			dev_warn(dev, "CVP profile %u param load failed: %d\n",
				 profile, ret);
		}
	}

	mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm)) {
			ret = PTR_ERR(mvm);
			goto err_put_cal;
		}
		rt->sessions[Q6VOICE_SERVICE_MVM] = mvm;
		mvm_created = true;
	}

	if ((have_devcfg || have_param) && !rt->mem_handle) {
		rt->cal_vaddr = q6dsp_dma_alloc(Q6VOICE_CAL_BUF_SIZE,
						&rt->cal_dma_addr,
						&rt->cal_dsp_addr);
		if (!rt->cal_vaddr) {
			ret = -ENOMEM;
			goto err_release;
		}
		ret = q6mvm_map_memory(mvm,
				       rt->cal_vaddr + Q6VOICE_CAL_TABLE_OFFSET,
				       rt->cal_dsp_addr + Q6VOICE_CAL_TABLE_OFFSET,
				       rt->cal_dsp_addr + Q6VOICE_CAL_DEVCFG_OFFSET,
				       Q6VOICE_CAL_MAP_SIZE, &rt->mem_handle);
		if (ret) {
			dev_err(dev, "failed to map CVP cal memory: %d\n", ret);
			goto err_release;
		}
	}

	cvp = rt->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		cvp = q6cvp_session_create(p->type, tx_port, rx_port,
					   tx_topo, rx_topo);
		if (IS_ERR(cvp)) {
			ret = PTR_ERR(cvp);
			goto err_release;
		}
		rt->sessions[Q6VOICE_SERVICE_CVP] = cvp;
		cvp_created = true;

		ret = q6cvp_set_dev_channels(cvp, tx_ch, rx_ch);
		if (ret) {
			dev_err(dev, "failed to set cvp dev channels (%u/%u): %d\n",
				tx_ch, rx_ch, ret);
			goto err_release;
		}

		ret = q6cvp_topology_commit(cvp);
		if (ret) {
			dev_err(dev, "failed to commit cvp topology (%#x/%#x): %d\n",
				tx_topo, rx_topo, ret);
			goto err_release;
		}

		if (have_devcfg && devcfg.size <= Q6VOICE_CAL_DEVCFG_MAX) {
			memcpy(rt->cal_vaddr + Q6VOICE_CAL_DEVCFG_OFFSET,
			       devcfg.data, devcfg.size);
			dma_wmb();
			ret = q6cvp_register_dev_cfg(cvp, rt->mem_handle,
						     rt->cal_dsp_addr + Q6VOICE_CAL_DEVCFG_OFFSET,
						     devcfg.size);
			if (ret) {
				dev_err(dev, "failed to register cvp devcfg: %d\n", ret);
				goto err_release;
			}
			rt->devcfg_registered = true;
		}

		if (have_param && param.size <= Q6VOICE_CAL_PARAM_MAX) {
			memcpy(rt->cal_vaddr + Q6VOICE_CAL_PARAM_OFFSET,
			       param.data, param.size);
			dma_wmb();
			ret = q6cvp_set_params(cvp, rt->mem_handle,
					       rt->cal_dsp_addr + Q6VOICE_CAL_PARAM_OFFSET,
					       param.size);
			if (ret) {
				dev_err(dev, "failed to set cvp params: %d\n", ret);
				goto err_release;
			}
		}
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto err_release;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto attach_err;
	}

	if (have_devcfg)
		q6core_cal_put(&devcfg);
	if (have_param)
		q6core_cal_put(&param);
	return 0;

attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
err_release:
	if (rt->devcfg_registered && rt->sessions[Q6VOICE_SERVICE_CVP]) {
		q6cvp_deregister_dev_cfg(rt->sessions[Q6VOICE_SERVICE_CVP]);
		rt->devcfg_registered = false;
	}
	if (cvp_created) {
		rt->sessions[Q6VOICE_SERVICE_CVP] = NULL;
		q6voice_session_release(cvp);
	}
	if (mvm_created) {
		q6voice_runtime_cleanup_cal(rt);
		rt->sessions[Q6VOICE_SERVICE_MVM] = NULL;
		q6voice_session_release(mvm);
	}
err_put_cal:
	if (have_devcfg)
		q6core_cal_put(&devcfg);
	if (have_param)
		q6core_cal_put(&param);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p->runtime), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture))
		goto out;

	p->runtime->started |= BIT(capture);

	/* Both RX and TX DAI streams must be active before enabling Q6Voice. */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;

	/* Deregister CVP devcfg and destroy CVP before unmapping MVM memory. */
	if (runtime->devcfg_registered && runtime->sessions[Q6VOICE_SERVICE_CVP]) {
		q6cvp_deregister_dev_cfg(runtime->sessions[Q6VOICE_SERVICE_CVP]);
		runtime->devcfg_registered = false;
	}
	if (runtime->sessions[Q6VOICE_SERVICE_CVP]) {
		q6voice_session_release(runtime->sessions[Q6VOICE_SERVICE_CVP]);
		runtime->sessions[Q6VOICE_SERVICE_CVP] = NULL;
	}
	if (runtime->sessions[Q6VOICE_SERVICE_CVS]) {
		q6voice_session_release(runtime->sessions[Q6VOICE_SERVICE_CVS]);
		runtime->sessions[Q6VOICE_SERVICE_CVS] = NULL;
	}
	q6voice_runtime_cleanup_cal(runtime);
	if (runtime->sessions[Q6VOICE_SERVICE_MVM]) {
		q6voice_session_release(runtime->sessions[Q6VOICE_SERVICE_MVM]);
		runtime->sessions[Q6VOICE_SERVICE_MVM] = NULL;
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int port;

	mutex_lock(&p->lock);
	port = capture ? p->tx_port : p->rx_port;
	mutex_unlock(&p->lock);

	return port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	mutex_lock(&p->lock);
	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
	mutex_unlock(&p->lock);
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

void q6voice_set_channels(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, unsigned int channels)
{
	struct q6voice_path *p = &v->paths[path];

	mutex_lock(&p->lock);
	if (capture)
		p->tx_channels = channels;
	else
		p->rx_channels = channels;
	mutex_unlock(&p->lock);
}
EXPORT_SYMBOL_GPL(q6voice_set_channels);

unsigned int q6voice_get_profile(struct q6voice *v)
{
	return READ_ONCE(v->profile);
}
EXPORT_SYMBOL_GPL(q6voice_get_profile);

int q6voice_set_profile(struct q6voice *v, unsigned int profile)
{
	enum q6voice_path_type path;
	unsigned int old;
	int ret = 0;

	if (profile >= Q6VOICE_PROFILE_COUNT)
		return -EINVAL;

	old = READ_ONCE(v->profile);
	if (old == profile)
		return 0;

	WRITE_ONCE(v->profile, profile);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->started == 3) {
			q6voice_path_stop(p);
			q6voice_path_destroy(p);

			p->runtime = kzalloc(sizeof(*p->runtime), GFP_KERNEL);
			if (!p->runtime) {
				WRITE_ONCE(v->profile, old);
				mutex_unlock(&p->lock);
				return -ENOMEM;
			}
			p->runtime->started = 3;

			ret = q6voice_path_start(p);
			if (ret) {
				dev_err(v->dev,
					"failed to reload path %d with profile %u: %d\n",
					path, profile, ret);
				WRITE_ONCE(v->profile, old);
				if (q6voice_path_start(p)) {
					kfree(p->runtime);
					p->runtime = NULL;
				}
				mutex_unlock(&p->lock);
				return ret;
			}
		}
		mutex_unlock(&p->lock);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(q6voice_set_profile);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");
