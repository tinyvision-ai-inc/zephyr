/*
 * Copyright (c) 2022 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT zephyr_cdc_raw

#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/sys/byteorder.h>

#include <zephyr/usb/usbd.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/usb/class/usb_cdc.h>
#include <zephyr/usb/class/usb_cdc_raw.h>

#include <zephyr/drivers/usb/udc.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(cdc_raw, CONFIG_USBD_CDC_RAW_LOG_LEVEL);

/* 115200 baud, 1 stop bit, no parity, 8 data bits (same default as usbd_cdc_acm) */
#define CDC_RAW_DEFAULT_LINECODING	{sys_cpu_to_le32(115200), 0, 0, 8}
#define CDC_ACM_DEFAULT_INT_EP_MPS	16
#define CDC_ACM_INTERVAL_DEFAULT	10000UL
#define CDC_ACM_FS_INT_EP_INTERVAL	USB_FS_INT_EP_INTERVAL(10000U)
#define CDC_ACM_HS_INT_EP_INTERVAL	USB_HS_INT_EP_INTERVAL(10000U)
#define CDC_ACM_SS_INT_EP_INTERVAL	USB_SS_INT_EP_INTERVAL(10000U)

#define CDC_ACM_BULK_EP_MPS		1024
#define CDC_ACM_INT_EP_MPS		64
#define CDC_ACM_INT_INTERVAL		0x0A

struct cdc_acm_desc {
	struct usb_association_descriptor iad;

	struct usb_if_descriptor if0;
	struct cdc_header_descriptor if0_header;
	struct cdc_cm_descriptor if0_cm;
	struct cdc_acm_descriptor if0_acm;
	struct cdc_union_descriptor if0_union;
	struct usb_ep_descriptor if0_fs_int_ep;
	struct usb_ep_descriptor if0_hs_int_ep;
	struct usb_ep_descriptor if0_ss_int_ep;
	struct usb_ss_endpoint_companion_descriptor if0_ss_int_comp;

	struct usb_if_descriptor if1;
	struct usb_ep_descriptor if1_fs_in_ep;
	struct usb_ep_descriptor if1_fs_out_ep;
	struct usb_ep_descriptor if1_hs_in_ep;
	struct usb_ep_descriptor if1_hs_out_ep;
	struct usb_ep_descriptor if1_ss_in_ep;
	struct usb_ss_endpoint_companion_descriptor if1_ss_in_comp;
	struct usb_ep_descriptor if1_ss_out_ep;
	struct usb_ss_endpoint_companion_descriptor if1_ss_out_comp;

	struct usb_desc_header nil_desc;
};

struct cdc_raw_data {
	/* Pointer to the associated USBD class node */
	struct usbd_class_data *c_data;
	/* Pointer to the class interface descriptors */
	struct cdc_acm_desc *const desc;
	const struct usb_desc_header **const fs_desc;
	const struct usb_desc_header **const hs_desc;
	const struct usb_desc_header **const ss_desc;
	/* Functions called when a read or write completes */
	cdc_raw_callback_t *read_callback;
	cdc_raw_callback_t *write_callback;
	/*
	 * SetControlLineState bitmap (DTR = bit 0, RTS = bit 1). Must be wide
	 * enough to hold wValue: as a bool, RTS-only (0x0002) collapsed to 1
	 * and cdc_raw_is_ready() reported DTR as asserted.
	 */
	uint16_t line_state;
	/*
	 * Line coding. CDC-RAW has no UART behind it, but the ACM functional
	 * descriptor advertises bmCapabilities BIT(1) (Set/Get_Line_Coding), so
	 * the host expects GET_LINE_CODING to return what it last set.
	 */
	struct cdc_acm_line_coding line_coding;
	/* Interface string so Windows can bind the composite function */
	struct usbd_desc_node *if_str_desc;
};

uint8_t usbd_cdc_raw_get_bulk_in(const struct device *dev)
{
	struct cdc_raw_data *data = dev->data;
	struct cdc_acm_desc *desc = data->desc;
	struct usbd_class_data *const c_data = data->c_data;
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);

	switch (usbd_bus_speed(uds_ctx)) {
	case USBD_SPEED_SS:
		return desc->if1_ss_in_ep.bEndpointAddress;
	case USBD_SPEED_HS:
		return desc->if1_hs_in_ep.bEndpointAddress;
	default:
		return desc->if1_fs_in_ep.bEndpointAddress;
	}
}

static uint8_t usbd_cdc_raw_get_bulk_out(struct usbd_class_data *const c_data)
{
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;
	struct cdc_acm_desc *desc = data->desc;

	switch (usbd_bus_speed(uds_ctx)) {
	case USBD_SPEED_SS:
		return desc->if1_ss_out_ep.bEndpointAddress;
	case USBD_SPEED_HS:
		return desc->if1_hs_out_ep.bEndpointAddress;
	default:
		return desc->if1_fs_out_ep.bEndpointAddress;
	}
}

int cdc_raw_read(const struct device *dev, struct net_buf *buf)
{
	struct cdc_raw_data *data = dev->data;
	struct usbd_class_data *const c_data = data->c_data;
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	memset(bi, 0, sizeof(struct udc_buf_info));
	bi->ep = usbd_cdc_raw_get_bulk_out(c_data);
	return usbd_ep_enqueue(c_data, buf);
}

int cdc_raw_write(const struct device *dev, struct net_buf *buf, bool zlp)
{
	struct cdc_raw_data *data = dev->data;
	struct usbd_class_data *const c_data = data->c_data;
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	memset(bi, 0, sizeof(struct udc_buf_info));
	bi->ep = usbd_cdc_raw_get_bulk_in(dev);
	bi->zlp = zlp; /* Flush the transfer or not */
	return usbd_ep_enqueue(c_data, buf);
}

void cdc_raw_set_read_callback(const struct device *dev, cdc_raw_callback_t *callback)
{
	struct cdc_raw_data *data = dev->data;

	data->read_callback = callback;
}

void cdc_raw_set_write_callback(const struct device *dev, cdc_raw_callback_t *callback)
{
	struct cdc_raw_data *data = dev->data;

	data->write_callback = callback;
}

bool cdc_raw_is_ready(const struct device *dev)
{
	struct cdc_raw_data *data = dev->data;

	return !!(data->line_state & SET_CONTROL_LINE_STATE_DTR);
}

static int usbd_cdc_raw_cth(struct usbd_class_data *const c_data,
			    const struct usb_setup_packet *const setup,
			    struct net_buf *const buf)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;

	if (setup->bRequest == GET_LINE_CODING) {
		if (buf == NULL) {
			errno = -ENOMEM;
			return 0;
		}

		net_buf_add_mem(buf, &data->line_coding,
				MIN(sizeof(data->line_coding), setup->wLength));
		return 0;
	}

	LOG_DBG("bmRequestType 0x%02x bRequest 0x%02x unsupported",
		setup->bmRequestType, setup->bRequest);
	errno = -ENOTSUP;
	return 0;
}

static int usbd_cdc_raw_ctd(struct usbd_class_data *const c_data,
			    const struct usb_setup_packet *const setup,
			    const struct net_buf *const buf)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;

	switch (setup->bRequest) {
	case SET_LINE_CODING:
		if (setup->wLength != sizeof(data->line_coding) || buf == NULL ||
		    buf->len < sizeof(data->line_coding)) {
			errno = -ENOTSUP;
			return 0;
		}

		/* Stored only so GET_LINE_CODING reads it back; no UART to reconfigure */
		memcpy(&data->line_coding, buf->data, sizeof(data->line_coding));
		return 0;

	case SET_CONTROL_LINE_STATE:
		LOG_DBG("Control line state 0x%04x", setup->wValue);
		data->line_state = setup->wValue;
		return 0;

	default:
		break;
	}

	/* bmCapabilities only advertises line coding / control line state */
	LOG_DBG("bmRequestType 0x%02x bRequest 0x%02x unsupported",
		setup->bmRequestType, setup->bRequest);
	errno = -ENOTSUP;
	return 0;
}

static int usbd_cdc_raw_preinit(const struct device *dev)
{
	return 0;
}

static int usbd_cdc_raw_init(struct usbd_class_data *const c_data)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;
	struct cdc_acm_desc *desc = data->desc;
	struct usbd_context *uds_ctx = usbd_class_get_ctx(c_data);

	desc->iad.bFirstInterface = desc->if0.bInterfaceNumber;
	desc->if0_union.bControlInterface = desc->if0.bInterfaceNumber;
	desc->if0_union.bSubordinateInterface0 = desc->if1.bInterfaceNumber;
	desc->if0_cm.bDataInterface = desc->if1.bInterfaceNumber;

	/*
	 * priv-tvai-usb 2902189 / 23f990a: unlabeled CDC-RAW made Windows
	 * fail the whole composite, so usbvideo.sys never bound UVC.
	 * Use usbd_str_desc_get_idx (ACM path); the upstream patch's
	 * ->str.idx / `== true` did not assign the index.
	 */
	if (data->if_str_desc != NULL && desc->if0.iInterface == 0) {
		if (usbd_add_descriptor(uds_ctx, data->if_str_desc)) {
			LOG_WRN("Failed to add CDC-RAW interface string descriptor");
		} else {
			const uint8_t idx = usbd_str_desc_get_idx(data->if_str_desc);

			desc->iad.iFunction = idx;
			desc->if0.iInterface = idx;
			desc->if1.iInterface = idx;
		}
	}

	return 0;
}

static int usbd_cdc_raw_request(struct usbd_class_data *const c_data,
				struct net_buf *buf, int err)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;
	struct udc_buf_info *bi = udc_get_buf_info(buf);

	if (bi->ep == usbd_cdc_raw_get_bulk_out(c_data) && data->read_callback) {
		LOG_DBG("CDC-RAW  read_callback");
		return data->read_callback(dev, buf, err);
	}
	if (bi->ep == usbd_cdc_raw_get_bulk_in(dev) && data->write_callback) {
		LOG_DBG("CDC-RAW write_callback");
		return data->write_callback(dev, buf, err);
	}
	return 0;
}

static void *usbd_cdc_raw_get_desc(struct usbd_class_data *const c_data,
				   const enum usbd_speed speed)
{
	const struct device *dev = usbd_class_get_private(c_data);
	struct cdc_raw_data *data = dev->data;

	switch (speed) {
	case USBD_SPEED_SS:
		return data->ss_desc;
	case USBD_SPEED_HS:
		return data->hs_desc;
	default:
		return data->fs_desc;
	}
}

struct usbd_class_api usbd_cdc_raw_api = {
	.request = usbd_cdc_raw_request,
	.control_to_host = usbd_cdc_raw_cth,
	.control_to_dev = usbd_cdc_raw_ctd,
	.init = usbd_cdc_raw_init,
	.get_desc = usbd_cdc_raw_get_desc,
};

#define CDC_ACM_DEFINE_DESCRIPTOR(n)						\
static struct cdc_acm_desc cdc_acm_desc_##n = {					\
	.iad = {								\
		.bLength = sizeof(struct usb_association_descriptor),		\
		.bDescriptorType = USB_DESC_INTERFACE_ASSOC,			\
		.bFirstInterface = 0,						\
		.bInterfaceCount = 0x02,					\
		.bFunctionClass = USB_BCC_CDC_CONTROL,				\
		.bFunctionSubClass = ACM_SUBCLASS,				\
		.bFunctionProtocol = 0,						\
		.iFunction = 0,							\
	},									\
										\
	.if0 = {								\
		.bLength = sizeof(struct usb_if_descriptor),			\
		.bDescriptorType = USB_DESC_INTERFACE,				\
		.bInterfaceNumber = 0,						\
		.bAlternateSetting = 0,						\
		.bNumEndpoints = 1,						\
		.bInterfaceClass = USB_BCC_CDC_CONTROL,				\
		.bInterfaceSubClass = ACM_SUBCLASS,				\
		.bInterfaceProtocol = 0,					\
		.iInterface = 0,						\
	},									\
										\
	.if0_header = {								\
		.bFunctionLength = sizeof(struct cdc_header_descriptor),	\
		.bDescriptorType = USB_DESC_CS_INTERFACE,			\
		.bDescriptorSubtype = HEADER_FUNC_DESC,				\
		.bcdCDC = sys_cpu_to_le16(USB_SRN_1_1),				\
	},									\
										\
	.if0_cm = {								\
		.bFunctionLength = sizeof(struct cdc_cm_descriptor),		\
		.bDescriptorType = USB_DESC_CS_INTERFACE,			\
		.bDescriptorSubtype = CALL_MANAGEMENT_FUNC_DESC,		\
		.bmCapabilities = 0,						\
		.bDataInterface = 1,						\
	},									\
										\
	.if0_acm = {								\
		.bFunctionLength = sizeof(struct cdc_acm_descriptor),		\
		.bDescriptorType = USB_DESC_CS_INTERFACE,			\
		.bDescriptorSubtype = ACM_FUNC_DESC,				\
		/* See CDC PSTN Subclass Chapter 5.3.2 */			\
		.bmCapabilities = BIT(1),					\
	},									\
										\
	.if0_union = {								\
		.bFunctionLength = sizeof(struct cdc_union_descriptor),		\
		.bDescriptorType = USB_DESC_CS_INTERFACE,			\
		.bDescriptorSubtype = UNION_FUNC_DESC,				\
		.bControlInterface = 0,						\
		.bSubordinateInterface0 = 1,					\
	},									\
										\
	.if0_fs_int_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(CDC_ACM_DEFAULT_INT_EP_MPS),	\
		.bInterval = CDC_ACM_FS_INT_EP_INTERVAL,			\
	},									\
										\
	.if0_hs_int_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(CDC_ACM_DEFAULT_INT_EP_MPS),	\
		.bInterval = CDC_ACM_HS_INT_EP_INTERVAL,			\
	},									\
										\
	.if0_ss_int_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x81,					\
		.bmAttributes = USB_EP_TYPE_INTERRUPT,				\
		.wMaxPacketSize = sys_cpu_to_le16(CDC_ACM_DEFAULT_INT_EP_MPS),	\
		.bInterval = CDC_ACM_SS_INT_EP_INTERVAL,			\
	},									\
										\
	.if0_ss_int_comp = {							\
		.bLength = sizeof(struct usb_ss_endpoint_companion_descriptor),	\
		.bDescriptorType = USB_DESC_ENDPOINT_COMPANION,			\
		.bMaxBurst = 0,							\
		.bmAttributes = 0,						\
		.wBytesPerInterval = 0,						\
	},									\
										\
	.if1 = {								\
		.bLength = sizeof(struct usb_if_descriptor),			\
		.bDescriptorType = USB_DESC_INTERFACE,				\
		.bInterfaceNumber = 1,						\
		.bAlternateSetting = 0,						\
		.bNumEndpoints = 2,						\
		.bInterfaceClass = USB_BCC_CDC_DATA,				\
		.bInterfaceSubClass = 0,					\
		.bInterfaceProtocol = 0,					\
		.iInterface = 0,						\
	},									\
										\
	.if1_fs_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(64U),				\
		.bInterval = 0,							\
	},									\
										\
	.if1_fs_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(64U),				\
		.bInterval = 0,							\
	},									\
										\
	.if1_hs_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(512U),			\
		.bInterval = 0,							\
	},									\
										\
	.if1_hs_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(512U),			\
		.bInterval = 0,							\
	},									\
										\
	.if1_ss_in_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x82,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(1024U),			\
		.bInterval = 0,							\
	},									\
										\
	.if1_ss_in_comp = {							\
		.bLength = sizeof(struct usb_ss_endpoint_companion_descriptor),	\
		.bDescriptorType = USB_DESC_ENDPOINT_COMPANION,			\
		.bMaxBurst = 15,						\
		.bmAttributes = 0,						\
		.wBytesPerInterval = 0,						\
	},									\
										\
	.if1_ss_out_ep = {							\
		.bLength = sizeof(struct usb_ep_descriptor),			\
		.bDescriptorType = USB_DESC_ENDPOINT,				\
		.bEndpointAddress = 0x01,					\
		.bmAttributes = USB_EP_TYPE_BULK,				\
		.wMaxPacketSize = sys_cpu_to_le16(1024U),			\
		.bInterval = 0,							\
	},									\
										\
	.if1_ss_out_comp = {							\
		.bLength = sizeof(struct usb_ss_endpoint_companion_descriptor),	\
		.bDescriptorType = USB_DESC_ENDPOINT_COMPANION,			\
		.bMaxBurst = 15,						\
		.bmAttributes = 0,						\
		.wBytesPerInterval = 0,						\
	},									\
										\
	.nil_desc = {								\
		.bLength = 0,							\
		.bDescriptorType = 0,						\
	},									\
};										\
										\
const static struct usb_desc_header *cdc_acm_fs_desc_##n[] = {			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.iad,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_header,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_cm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_acm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_union,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_fs_int_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_fs_in_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_fs_out_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.nil_desc,			\
};										\
										\
const static struct usb_desc_header *cdc_acm_hs_desc_##n[] = {			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.iad,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_header,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_cm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_acm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_union,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_hs_int_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_hs_in_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_hs_out_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.nil_desc,			\
};										\
										\
const static struct usb_desc_header *cdc_acm_ss_desc_##n[] = {			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.iad,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_header,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_cm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_acm,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_union,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_ss_int_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if0_ss_int_comp,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1,			\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_ss_in_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_ss_in_comp,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_ss_out_ep,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.if1_ss_out_comp,		\
	(struct usb_desc_header *) &cdc_acm_desc_##n.nil_desc,			\
}

#define USBD_CDC_RAW_DT_DEVICE_DEFINE(n)					\
	BUILD_ASSERT(DT_INST_ON_BUS(n, usb),					\
		     "node " DT_NODE_PATH(DT_DRV_INST(n))			\
		     " is not assigned to a USB device controller");		\
										\
	CDC_ACM_DEFINE_DESCRIPTOR(n);						\
										\
	USBD_DESC_STRING_DEFINE(cdc_raw_if_str_desc_##n,			\
				"CDC_RAW",					\
				USBD_DUT_STRING_INTERFACE);			\
	USBD_DEFINE_CLASS(cdc_raw_##n,						\
			  &usbd_cdc_raw_api,					\
			  (void *)DEVICE_DT_GET(DT_DRV_INST(n)), NULL);		\
										\
	static struct cdc_raw_data data_##n = {					\
		.c_data = &cdc_raw_##n,						\
		.desc = &cdc_acm_desc_##n,					\
		.fs_desc = cdc_acm_fs_desc_##n,					\
		.hs_desc = cdc_acm_hs_desc_##n,					\
		.ss_desc = cdc_acm_ss_desc_##n,					\
		.if_str_desc = &cdc_raw_if_str_desc_##n,			\
		.line_coding = CDC_RAW_DEFAULT_LINECODING,			\
	};									\
										\
	DEVICE_DT_INST_DEFINE(n, usbd_cdc_raw_preinit, NULL,			\
		&data_##n, NULL,						\
		POST_KERNEL, CONFIG_SERIAL_INIT_PRIORITY,			\
		NULL);

DT_INST_FOREACH_STATUS_OKAY(USBD_CDC_RAW_DT_DEVICE_DEFINE);
