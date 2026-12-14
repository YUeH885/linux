/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __DWC3_QCOM_ICC_H
#define __DWC3_QCOM_ICC_H

#include <linux/device.h>
#include <linux/interconnect.h>
#include <linux/of.h>
#include <linux/usb/ch9.h>

struct dwc3_qcom_icc {
	struct icc_bulk_data paths[3];
	int num_paths;
};

static inline int dwc3_qcom_icc_init(struct device *dev, struct dwc3_qcom_icc *icc,
				    enum usb_device_speed max_speed)
{
	struct icc_bulk_data *paths = icc->paths;
	int ret;

	paths[0].name = "usb-ddr";
	if (max_speed >= USB_SPEED_SUPER || max_speed == USB_SPEED_UNKNOWN) {
		paths[0].avg_bw = MBps_to_icc(1000);
		paths[0].peak_bw = MBps_to_icc(2500);
	} else {
		paths[0].avg_bw = MBps_to_icc(240);
		paths[0].peak_bw = MBps_to_icc(700);
	}
	paths[1].name = "apps-usb";
	paths[1].peak_bw = MBps_to_icc(40);
	icc->num_paths = 2;

	if (of_property_match_string(dev->of_node, "interconnect-names", "usb-ipa") >= 0) {
		paths[2].name = "usb-ipa";
		paths[2].peak_bw = kBps_to_icc(2400);
		icc->num_paths++;
	}

	ret = of_icc_bulk_get(dev, icc->num_paths, paths);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get interconnect paths\n");

	ret = icc_bulk_set_bw(icc->num_paths, paths);
	if (ret)
		icc_bulk_put(icc->num_paths, paths);

	return ret;
}

static inline void dwc3_qcom_icc_exit(struct dwc3_qcom_icc *icc)
{
	icc_bulk_put(icc->num_paths, icc->paths);
}

#endif /* __DWC3_QCOM_ICC_H */
