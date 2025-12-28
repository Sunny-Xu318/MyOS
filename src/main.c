#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <zephyr/fs/fs.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/usb/usbd.h>
#include <zephyr/usb/class/usbd_msc.h>
#include <zephyr/usb/usbh.h>
#include <zephyr/usb/usb_ch9.h>
#include <zephyr/drivers/usb/uhc.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/net/buf.h>
#include <zephyr/sys/byteorder.h>
#include <string.h>
#include <stdlib.h>
#include "event_queue.h"
#include "myos.h"
#include <ff.h>
#include "myos_port.h"
#include "myos_config.h"
#include "myos_sync.h"
#include "test_sync.h"

LOG_MODULE_REGISTER(myos_app, LOG_LEVEL_INF);

/* Host-side helpers are internal; replicate needed pieces from usbh_device.h/ch9.h. */
enum usb_device_state {
	USB_STATE_NOTCONNECTED,
	USB_STATE_DEFAULT,
	USB_STATE_ADDRESSED,
	USB_STATE_CONFIGURED,
};

struct usb_device {
	struct usbh_contex *ctx;
	struct usb_device_descriptor dev_desc;
	enum usb_device_state state;
	uint8_t actual_cfg;
	uint8_t addr;
};

struct usb_device *usbh_device_get_any(struct usbh_contex *const ctx);
int usbh_req_desc_dev(struct usb_device *const udev,
		      struct usb_device_descriptor *const desc);
int usbh_req_desc_cfg(struct usb_device *const udev,
		      const uint8_t index,
		      const uint16_t len,
		      struct usb_cfg_descriptor *const desc);
int usbh_req_desc(struct usb_device *const udev,
		  const uint8_t type, const uint8_t index,
		  const uint16_t id,
		  const uint16_t len,
		  struct net_buf *const data);
int usbh_req_set_address(struct usb_device *const udev, const uint8_t addr);
int usbh_req_set_cfg(struct usb_device *const udev, const uint8_t cfg);

static inline struct uhc_transfer *usbh_xfer_alloc(struct usb_device *udev,
						   const uint8_t ep,
						   const uint8_t attrib,
						   const uint16_t mps,
						   const uint16_t timeout,
						   void *const cb)
{
	struct usbh_contex *const ctx = udev->ctx;

	return uhc_xfer_alloc(ctx->dev, udev->addr, ep, attrib, mps, timeout, udev, cb);
}

static inline int usbh_xfer_buf_add(const struct usb_device *udev,
				    struct uhc_transfer *const xfer,
				    struct net_buf *buf)
{
	struct usbh_contex *const ctx = udev->ctx;

	return uhc_xfer_buf_add(ctx->dev, xfer, buf);
}

static inline struct net_buf *usbh_xfer_buf_alloc(struct usb_device *udev,
						  const size_t size)
{
	struct usbh_contex *const ctx = udev->ctx;
	return uhc_xfer_buf_alloc(ctx->dev, size);
}

static inline void usbh_xfer_buf_free(const struct usb_device *udev,
				      struct net_buf *const buf)
{
	struct usbh_contex *const ctx = udev->ctx;
	uhc_xfer_buf_free(ctx->dev, buf);
}

static inline int usbh_xfer_free(const struct usb_device *udev,
				 struct uhc_transfer *const xfer)
{
	struct usbh_contex *const ctx = udev->ctx;

	return uhc_xfer_free(ctx->dev, xfer);
}

static inline int usbh_xfer_enqueue(const struct usb_device *udev,
				    struct uhc_transfer *const xfer)
{
	struct usbh_contex *const ctx = udev->ctx;

	return uhc_ep_enqueue(ctx->dev, xfer);
}

/* Expose the RAM disk defined in the DTS (disk-name = "RAM") as a MSC LUN. */
USBD_DEFINE_MSC_LUN(RAM, "Zephyr", "RAMDisk", "0.00");

/* Basic device / string descriptors and a single full-speed configuration. */
USBD_DEVICE_DEFINE(contest_usbd,
		   DEVICE_DT_GET(DT_NODELABEL(udc0)),
		   0x2fe3, /* Zephyr VID (for samples) */
		   0x0001  /* simple PID */);

USBD_DESC_LANG_DEFINE(contest_lang);
USBD_DESC_MANUFACTURER_DEFINE(contest_mfr, "ContestOS");
USBD_DESC_PRODUCT_DEFINE(contest_product, "Contest MSC Device");
USBD_DESC_SERIAL_NUMBER_DEFINE(contest_sn);

/* Self/remote-wakeup bits cleared, bMaxPower = 100mA (50 * 2mA). */
static const uint8_t fs_attributes = 0;
USBD_CONFIGURATION_DEFINE(contest_fs_config, fs_attributes, 50);

/* --- USB host MSC (virtual U-disk) --------------------------------------- */

#define USB_MNT_POINT "/RAM:"
#define RAM_MNT_POINT "/RAM:"
#define USB_DISK_NAME "RAM"
#define MYOS_RAM_DEV "MYRAM"

USBH_CONTROLLER_DEFINE(uhs_ctx, DEVICE_DT_GET(DT_NODELABEL(uhc0)));

struct msc_host_ctx {
	struct usb_device *udev;
	uint8_t ep_in;
	uint8_t ep_out;
	uint16_t mps_in;
	uint16_t mps_out;
	uint32_t block_size;
	uint32_t block_count;
	bool ready;
};

static struct msc_host_ctx msc_host;
static struct myos_sem msc_sem;
static size_t last_xfer_len;
static uint32_t cbw_tag;
static bool usb_mounted;
static const char *active_mnt = RAM_MNT_POINT;
static uint64_t rt_last_timer_isr_us;

struct rt_metrics {
	uint64_t isr2task_max_us;
	uint64_t isr2task_sum_us;
	uint32_t isr2task_samples;

	uint64_t sleep1_err_max_us;
	uint64_t sleep1_err_sum_us;
	uint32_t sleep1_samples;

	uint64_t disk_read_us;
	uint64_t disk_write_us;
};

static struct rt_metrics rt_stats;
static struct k_timer rt_timer;

static void rt_stats_add_isr2task(uint64_t delta_us)
{
	rt_stats.isr2task_samples++;
	rt_stats.isr2task_sum_us += delta_us;
	if (delta_us > rt_stats.isr2task_max_us) {
		rt_stats.isr2task_max_us = delta_us;
	}
}

static void rt_stats_add_sleep_err(uint64_t err_us)
{
	rt_stats.sleep1_samples++;
	rt_stats.sleep1_err_sum_us += err_us;
	if (err_us > rt_stats.sleep1_err_max_us) {
		rt_stats.sleep1_err_max_us = err_us;
	}
}

static void rt_timer_expiry(struct k_timer *t)
{
	ARG_UNUSED(t);
	rt_last_timer_isr_us = myos_port_now_us();
	struct myos_event ev = {
		.type = MYOS_EV_TIMER,
		.data = 0,
	};
	myos_evtq_push(ev);
}

static int msc_sync_cb(struct usb_device *const udev, struct uhc_transfer *const xfer)
{
	ARG_UNUSED(udev);
	if (xfer->buf) {
		last_xfer_len = xfer->buf->len;
	} else {
		last_xfer_len = 0;
	}
	myos_sem_give(&msc_sem);
	return 0;
}

static int msc_bulk_xfer(uint8_t ep, uint16_t mps, void *buf, size_t len,
			 bool dir_in, size_t *rx_len)
{
	struct usb_device *udev = msc_host.udev;
	struct uhc_transfer *xfer;
	struct net_buf *nbuf = NULL;
	int ret;

	last_xfer_len = 0;

	xfer = usbh_xfer_alloc(udev, ep, USB_EP_TYPE_BULK, mps, 2000, (void *)msc_sync_cb);
	if (!xfer) {
		return -ENOMEM;
	}

	if (len) {
		nbuf = usbh_xfer_buf_alloc(udev, len);
		if (!nbuf) {
			usbh_xfer_free(udev, xfer);
			return -ENOMEM;
		}
		if (!dir_in) {
			if (net_buf_tailroom(nbuf) < len) {
				usbh_xfer_buf_free(udev, nbuf);
				usbh_xfer_free(udev, xfer);
				return -ENOMEM;
			}
			net_buf_add_mem(nbuf, buf, len);
		}
		ret = usbh_xfer_buf_add(udev, xfer, nbuf);
		if (ret) {
			usbh_xfer_buf_free(udev, nbuf);
			usbh_xfer_free(udev, xfer);
			return ret;
		}
	}

	ret = usbh_xfer_enqueue(udev, xfer);
	if (ret) {
		if (nbuf) {
			usbh_xfer_buf_free(udev, nbuf);
		}
		usbh_xfer_free(udev, xfer);
		return ret;
	}

	if (myos_sem_take(&msc_sem, 5000) != 0) {
		ret = -ETIMEDOUT;
		uhc_ep_dequeue(uhs_ctx.dev, xfer);
		/* allow freeing even if still marked queued */
		xfer->queued = 0;
	} else if (xfer->err) {
		ret = xfer->err;
	}

	if (dir_in && ret == 0 && buf && nbuf) {
		size_t copy_len = MIN(len, last_xfer_len);
		memcpy(buf, nbuf->data, copy_len);
		if (rx_len) {
			*rx_len = copy_len;
		}
	} else if (rx_len) {
		*rx_len = dir_in ? last_xfer_len : len;
	}

	usbh_xfer_free(udev, xfer);
	return ret;
}

struct __packed msc_cbw {
	uint32_t sig;
	uint32_t tag;
	uint32_t data_len;
	uint8_t flags;
	uint8_t lun;
	uint8_t cb_len;
	uint8_t cb[16];
};

struct __packed msc_csw {
	uint32_t sig;
	uint32_t tag;
	uint32_t residue;
	uint8_t status;
};

static int msc_scsi_cmd(const uint8_t *cb, uint8_t cb_len,
			void *data, uint32_t data_len, bool dir_in)
{
	struct msc_cbw cbw = {0};
	struct msc_csw csw = {0};
	int ret;

	cbw.sig = sys_cpu_to_le32(0x43425355);
	cbw.tag = sys_cpu_to_le32(++cbw_tag);
	cbw.data_len = sys_cpu_to_le32(data_len);
	cbw.flags = dir_in ? 0x80 : 0x00;
	cbw.lun = 0;
	cbw.cb_len = cb_len;
	memcpy(cbw.cb, cb, cb_len);

	ret = msc_bulk_xfer(msc_host.ep_out, msc_host.mps_out, &cbw, sizeof(cbw), false, NULL);
	if (ret) {
		LOG_ERR("CBW xfer err %d", ret);
		return ret;
	}

	if (data_len) {
		ret = msc_bulk_xfer(dir_in ? msc_host.ep_in : msc_host.ep_out,
				    dir_in ? msc_host.mps_in : msc_host.mps_out,
				    data, data_len, dir_in, NULL);
		if (ret) {
			LOG_ERR("Data xfer err %d", ret);
			return ret;
		}
	}

	size_t rx_len = 0;
	ret = msc_bulk_xfer(msc_host.ep_in, msc_host.mps_in, &csw, sizeof(csw), true, &rx_len);
	if (ret) {
		LOG_ERR("CSW xfer err %d", ret);
		return ret;
	}

	if (rx_len < sizeof(csw)) {
		LOG_ERR("CSW len too short %zu", rx_len);
		return -EIO;
	}

	if (sys_le32_to_cpu(csw.sig) != 0x53425355 ||
	    sys_le32_to_cpu(csw.tag) != sys_le32_to_cpu(cbw.tag) ||
	    csw.status != 0) {
		LOG_ERR("CSW bad sig/tag/status sig=%08x tag=%08x st=%u",
			sys_le32_to_cpu(csw.sig), sys_le32_to_cpu(csw.tag), csw.status);
		return -EIO;
	}

	return 0;
}

static int msc_read_capacity(void)
{
	uint8_t cb[10] = {0};
	uint8_t data[8] = {0};
	int ret;

	cb[0] = 0x25; /* READ CAPACITY (10) */
	ret = msc_scsi_cmd(cb, sizeof(cb), data, sizeof(data), true);
	if (ret) {
		return ret;
	}

	uint32_t last_lba = sys_get_be32(&data[0]);
	uint32_t block_len = sys_get_be32(&data[4]);

	msc_host.block_count = last_lba + 1;
	msc_host.block_size = block_len;
	return 0;
}

static int msc_read_blocks(uint32_t lba, uint32_t count, uint8_t *buf)
{
	if (!msc_host.ready) {
		return -ENODEV;
	}
	while (count--) {
		uint8_t cb[10] = {0};
		uint32_t len = msc_host.block_size;
		cb[0] = 0x28; /* READ (10) */
		cb[2] = (lba >> 24) & 0xff;
		cb[3] = (lba >> 16) & 0xff;
		cb[4] = (lba >> 8) & 0xff;
		cb[5] = lba & 0xff;
		cb[7] = 0;
		cb[8] = 1;

		int ret = msc_scsi_cmd(cb, sizeof(cb), buf, len, true);
		if (ret) {
			return ret;
		}

		buf += len;
		lba++;
	}
	return 0;
}

static int msc_write_blocks(uint32_t lba, uint32_t count, const uint8_t *buf)
{
	if (!msc_host.ready) {
		return -ENODEV;
	}
	while (count--) {
		uint8_t cb[10] = {0};
		uint32_t len = msc_host.block_size;
		cb[0] = 0x2a; /* WRITE (10) */
		cb[2] = (lba >> 24) & 0xff;
		cb[3] = (lba >> 16) & 0xff;
		cb[4] = (lba >> 8) & 0xff;
		cb[5] = lba & 0xff;
		cb[7] = 0;
		cb[8] = 1;

		int ret = msc_scsi_cmd(cb, sizeof(cb), (void *)buf, len, false);
		if (ret) {
			return ret;
		}

		buf += len;
		lba++;
	}
	return 0;
}

static int find_msc_endpoints(const uint8_t *cfg, size_t len)
{
	size_t off = 0;
	bool iface_ok = false;

	while (off + 1 < len) {
		uint8_t dlen = cfg[off];
		uint8_t dtype = cfg[off + 1];

		if (dlen < 2 || off + dlen > len) {
			break;
		}

		if (dtype == USB_DESC_INTERFACE && dlen >= sizeof(struct usb_if_descriptor)) {
			const struct usb_if_descriptor *ifd =
				(const struct usb_if_descriptor *)&cfg[off];
			if (ifd->bInterfaceClass == USB_BCC_MASS_STORAGE &&
			    ifd->bInterfaceSubClass == 0x06 &&
			    ifd->bInterfaceProtocol == 0x50) {
				iface_ok = true;
			} else {
				iface_ok = false;
			}
		} else if (dtype == USB_DESC_ENDPOINT &&
			   dlen >= sizeof(struct usb_ep_descriptor) &&
			   iface_ok) {
			const struct usb_ep_descriptor *epd =
				(const struct usb_ep_descriptor *)&cfg[off];
			if ((epd->bmAttributes & USB_EP_TRANSFER_TYPE_MASK) != USB_EP_TYPE_BULK) {
				off += dlen;
				continue;
			}
			uint16_t mps = sys_le16_to_cpu(epd->wMaxPacketSize);
			if (USB_EP_DIR_IS_IN(epd->bEndpointAddress)) {
				msc_host.ep_in = epd->bEndpointAddress;
				msc_host.mps_in = mps;
			} else {
				msc_host.ep_out = epd->bEndpointAddress;
				msc_host.mps_out = mps;
			}
		}

		off += dlen;
	}

	return (msc_host.ep_in && msc_host.ep_out) ? 0 : -ENODEV;
}

static int usb_host_msc_enumerate(void)
{
	struct usb_device_descriptor dev_desc;
	struct usb_cfg_descriptor cfg_hdr;
	struct net_buf *cfg_buf;
	int ret;

	ret = usbh_req_desc_dev(msc_host.udev, &dev_desc);
	if (ret) {
		LOG_ERR("usbh_req_desc_dev failed: %d", ret);
		return ret;
	}

	ret = usbh_req_set_address(msc_host.udev, 1);
	if (ret) {
		LOG_ERR("usbh_req_set_address failed: %d", ret);
		return ret;
	}

	ret = usbh_req_desc_cfg(msc_host.udev, 0, sizeof(cfg_hdr), &cfg_hdr);
	if (ret) {
		LOG_ERR("usbh_req_desc_cfg hdr failed: %d", ret);
		return ret;
	}
	if (cfg_hdr.wTotalLength == 0) {
		LOG_ERR("cfg wTotalLength is zero");
		return -EINVAL;
	}

	cfg_buf = usbh_xfer_buf_alloc(msc_host.udev, cfg_hdr.wTotalLength);
	if (!cfg_buf) {
		LOG_ERR("cfg buffer alloc failed");
		return -ENOMEM;
	}

	ret = usbh_req_desc(msc_host.udev, USB_DESC_CONFIGURATION, 0, 0,
			    cfg_hdr.wTotalLength, cfg_buf);
	if (ret == 0) {
		ret = find_msc_endpoints(cfg_buf->data, cfg_buf->len);
		if (ret) {
			LOG_ERR("MSC endpoints not found");
		}
	} else {
		LOG_ERR("usbh_req_desc cfg failed: %d", ret);
	}
	usbh_xfer_buf_free(msc_host.udev, cfg_buf);
	if (ret) {
		return ret;
	}

	ret = usbh_req_set_cfg(msc_host.udev, cfg_hdr.bConfigurationValue);
	if (ret) {
		LOG_ERR("usbh_req_set_cfg failed: %d", ret);
		return ret;
	}

	uint8_t cb[6] = {0};
	cb[0] = 0x00; /* TEST UNIT READY */
	ret = msc_scsi_cmd(cb, sizeof(cb), NULL, 0, true);
	if (ret) {
		LOG_ERR("SCSI TEST UNIT READY failed: %d", ret);
		return ret;
	}

	ret = msc_read_capacity();
	if (ret) {
		LOG_ERR("SCSI READ CAPACITY failed: %d", ret);
		return ret;
	}

	return 0;
}

static int usb_host_msc_init(void)
{
	int ret;

	if (msc_host.ready) {
		return 0;
	}

	memset(&msc_host, 0, sizeof(msc_host));
	msc_host.udev = usbh_device_get_any(&uhs_ctx);
	msc_host.ready = false;
	cbw_tag = 0;

	ret = usbh_init(&uhs_ctx);
	if (ret && ret != -EALREADY) {
		LOG_ERR("usbh_init failed: %d", ret);
		return ret;
	}

	ret = usbh_enable(&uhs_ctx);
	if (ret && ret != -EALREADY) {
		LOG_ERR("usbh_enable failed: %d", ret);
		return ret;
	}

	/* Ensure bus activity on virtual controller (only if freshly enabled) */
	if (ret == 0) {
		uhc_bus_reset(uhs_ctx.dev);
		uhc_sof_enable(uhs_ctx.dev);
		uhc_bus_resume(uhs_ctx.dev);
		k_msleep(20);
	}

	ret = usb_host_msc_enumerate();
	if (ret) {
		LOG_ERR("MSC enumerate failed: %d", ret);
		return ret;
	}

	msc_host.ready = true;
	LOG_INF("USB host MSC ready: blocks=%u size=%u",
		(unsigned)msc_host.block_count, (unsigned)msc_host.block_size);
	return 0;
}

static int usb_disk_init(struct disk_info *disk)
{
	ARG_UNUSED(disk);
	if (msc_host.ready) {
		return 0;
	}
	int ret = usb_host_msc_init();
	if (ret) {
		LOG_ERR("usb_host_msc_init failed: %d", ret);
	}
	return ret;
}

static int usb_disk_status(struct disk_info *disk)
{
	ARG_UNUSED(disk);
	return msc_host.ready ? DISK_STATUS_OK : DISK_STATUS_NOMEDIA;
}

static int usb_disk_read(struct disk_info *disk, uint8_t *data_buf,
			 uint32_t start_sector, uint32_t num_sector)
{
	ARG_UNUSED(disk);
	if (!msc_host.ready) {
		return -ENODEV;
	}
	int ret = msc_read_blocks(start_sector, num_sector, data_buf);
	if (ret) {
		LOG_ERR("disk read err %d lba=%u cnt=%u", ret, start_sector, num_sector);
	}
	return ret;
}

static int usb_disk_write(struct disk_info *disk, const uint8_t *data_buf,
			  uint32_t start_sector, uint32_t num_sector)
{
	ARG_UNUSED(disk);
	if (!msc_host.ready) {
		return -ENODEV;
	}
	int ret = msc_write_blocks(start_sector, num_sector, data_buf);
	if (ret) {
		LOG_ERR("disk write err %d lba=%u cnt=%u", ret, start_sector, num_sector);
	}
	return ret;
}

static int usb_disk_ioctl(struct disk_info *disk, uint8_t cmd, void *buff)
{
	ARG_UNUSED(disk);

	switch (cmd) {
	case DISK_IOCTL_GET_SECTOR_COUNT:
		if (!msc_host.ready) {
			return -ENODEV;
		}
		*(uint32_t *)buff = msc_host.block_count;
		return 0;
	case DISK_IOCTL_GET_SECTOR_SIZE:
		if (!msc_host.ready) {
			return -ENODEV;
		}
		*(uint32_t *)buff = msc_host.block_size;
		return 0;
	case DISK_IOCTL_CTRL_SYNC:
		return 0;
	case DISK_IOCTL_CTRL_INIT:
		return usb_host_msc_init();
	default:
		return -EINVAL;
	}
}

static const struct disk_operations usb_disk_ops = {
	.init = usb_disk_init,
	.status = usb_disk_status,
	.read = usb_disk_read,
	.write = usb_disk_write,
	.ioctl = usb_disk_ioctl,
};

static struct disk_info usb_disk = {
	.name = USB_DISK_NAME,
	.ops = &usb_disk_ops,
};

/* UART RX ring buffer */
#define UART_RX_BUF_SIZE 256
static uint8_t uart_rx_buf[UART_RX_BUF_SIZE];
static struct ring_buf uart_ring;
static const struct device *uart_dev;
static volatile bool uart_evt_pending;

/* GPIO (LED0) */
static const struct gpio_dt_spec led0 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static bool led_ready;

static void uart_isr(const struct device *dev, void *user_data)
{
	ARG_UNUSED(user_data);
	uint8_t c;
	int wrote = 0;

	while (uart_irq_update(dev) && uart_irq_is_pending(dev)) {
		if (uart_irq_rx_ready(dev)) {
			while (uart_fifo_read(dev, &c, 1) == 1) {
				wrote += ring_buf_put(&uart_ring, &c, 1);
			}
		}
	}

	if (wrote > 0 && !uart_evt_pending) {
		struct myos_event ev = {
			.type = MYOS_EV_UART_RX,
			.data = wrote,
		};
		if (myos_evtq_push(ev) == 0) {
			uart_evt_pending = true;
		}
	}
}

static int uart_setup(void)
{
	uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
	if (!device_is_ready(uart_dev)) {
		LOG_ERR("UART device not ready");
		return -ENODEV;
	}

	ring_buf_init(&uart_ring, UART_RX_BUF_SIZE, uart_rx_buf);
	uart_evt_pending = false;

	uart_irq_callback_user_data_set(uart_dev, uart_isr, NULL);
	uart_irq_rx_enable(uart_dev);
	return 0;
}

static int gpio_setup(void)
{
	if (!device_is_ready(led0.port)) {
		LOG_ERR("LED0 GPIO not ready");
		return -ENODEV;
	}
	int rc = gpio_pin_configure_dt(&led0, GPIO_OUTPUT_INACTIVE);
	if (rc) {
		LOG_ERR("gpio configure failed: %d", rc);
		return rc;
	}
	led_ready = true;
	return 0;
}

static int contest_usb_init(void)
{
	int err;

	/* String descriptors */
	err = usbd_add_descriptor(&contest_usbd, &contest_lang);
	if (err) {
		LOG_ERR("Add lang descriptor failed: %d", err);
		return err;
	}
	err = usbd_add_descriptor(&contest_usbd, &contest_mfr);
	if (err) {
		LOG_ERR("Add manufacturer descriptor failed: %d", err);
		return err;
	}
	err = usbd_add_descriptor(&contest_usbd, &contest_product);
	if (err) {
		LOG_ERR("Add product descriptor failed: %d", err);
		return err;
	}
	err = usbd_add_descriptor(&contest_usbd, &contest_sn);
	if (err) {
		LOG_ERR("Add serial descriptor failed: %d", err);
		return err;
	}

	/* Configuration and classes */
	err = usbd_add_configuration(&contest_usbd, USBD_SPEED_FS,
				     &contest_fs_config);
	if (err) {
		LOG_ERR("Add FS configuration failed: %d", err);
		return err;
	}

	err = usbd_register_all_classes(&contest_usbd, USBD_SPEED_FS, 1);
	if (err) {
		LOG_ERR("Register classes failed: %d", err);
		return err;
	}

	err = usbd_init(&contest_usbd);
	if (err) {
		LOG_ERR("usbd_init failed: %d", err);
		return err;
	}

	err = usbd_enable(&contest_usbd);
	if (err) {
		LOG_ERR("usbd_enable failed: %d", err);
		return err;
	}

	LOG_INF("USB device (virtual UDC + MSC) enabled");
	return 0;
}

static int mount_usb_disk(void)
{
	static struct fs_mount_t mnt;
	static FATFS fat_fs;
	int rc;
	static bool mounted;

	if (!msc_host.ready) {
		rc = usb_host_msc_init();
		if (rc) {
			LOG_ERR("usb_host_msc_init failed: %d", rc);
			return rc;
		}
	}

	/* If already mounted once, skip re-mount */
	if (mounted && usb_mounted) {
		LOG_INF("USB disk already mounted");
		return 0;
	}

	rc = disk_access_register(&usb_disk);
	if (rc != 0 && rc != -EALREADY) {
		LOG_ERR("disk register failed: %d", rc);
		return rc;
	}

	rc = disk_access_ioctl(USB_DISK_NAME, DISK_IOCTL_CTRL_INIT, NULL);
	if (rc != 0 && rc != -EALREADY) {
		LOG_ERR("disk init failed: %d", rc);
		return rc;
	}

	uint32_t sectors = 0, ssize = 0;
	if (disk_access_ioctl(USB_DISK_NAME, DISK_IOCTL_GET_SECTOR_COUNT, &sectors) == 0 &&
	    disk_access_ioctl(USB_DISK_NAME, DISK_IOCTL_GET_SECTOR_SIZE, &ssize) == 0) {
		LOG_INF("disk info: sectors=%u size=%u", (unsigned)sectors, (unsigned)ssize);
	}

	mnt.type = FS_FATFS;
	mnt.fs_data = &fat_fs;
	mnt.storage_dev = (void *)"RAM:"; /* logical drive string */
	mnt.mnt_point = USB_MNT_POINT;    /* "/RAM:" */

	rc = fs_mount(&mnt);
	if (rc != 0) {
		LOG_ERR("fs_mount failed: %d, try mkfs", rc);
		rc = fs_mkfs(FS_FATFS, (uintptr_t)mnt.storage_dev, NULL, 0);
		if (rc != 0) {
			LOG_ERR("fs_mkfs failed: %d", rc);
			return rc;
		}
		/* After mkfs, re-init disk to refresh state */
		disk_access_ioctl(USB_DISK_NAME, DISK_IOCTL_CTRL_DEINIT, NULL);
		disk_access_ioctl(USB_DISK_NAME, DISK_IOCTL_CTRL_INIT, NULL);
		rc = fs_mount(&mnt);
		if (rc != 0) {
			LOG_ERR("fs_mount after mkfs failed: %d", rc);
			return rc;
		}
	}

	usb_mounted = true;
	mounted = true;
	active_mnt = USB_MNT_POINT;
	LOG_INF("Mounted USB disk at %s", USB_MNT_POINT);
	return 0;
}

static int mount_ram_fallback(void)
{
	static struct fs_mount_t mnt;
	static FATFS fat_fs;
	int rc;
	uint32_t sectors = 0, ssize = 0;

	mnt.type = FS_FATFS;
	mnt.fs_data = &fat_fs;
	mnt.storage_dev = (void *)"RAM:"; /* mkfs expects logical drive string */
	mnt.mnt_point = RAM_MNT_POINT;    /* "/RAM:" */

	rc = disk_access_init("RAM");
	if (rc) {
		LOG_DBG("usb disk init failed: %d", rc);
		return rc;
	}
	if (disk_access_ioctl("RAM", DISK_IOCTL_GET_SECTOR_COUNT, &sectors) == 0 &&
	    disk_access_ioctl("RAM", DISK_IOCTL_GET_SECTOR_SIZE, &ssize) == 0) {
		/* Optional debug: usb disk info: sectors=%u size=%u */
	}

	/* Quick LBA0 sanity for RAM disk */
	if (ssize <= 512) {
		uint8_t buf[512];
		memset(buf, 0xA5, ssize);
		rc = disk_access_write("RAM", buf, 0, 1);
		if (rc) {
			LOG_DBG("usb LBA0 write failed: %d", rc);
			return rc;
		}
		memset(buf, 0x00, ssize);
		rc = disk_access_read("RAM", buf, 0, 1);
		if (rc) {
			LOG_DBG("usb LBA0 readback failed: %d", rc);
			return rc;
		}
		/* Optional debug: usb LBA0 readback[0]=0x%02x */

		/* Test another sector to ensure range is valid */
		memset(buf, 0x3C, ssize);
		rc = disk_access_write("RAM", buf, 10, 1);
		if (rc) {
			LOG_DBG("usb LBA10 write failed: %d", rc);
			return rc;
		}
		memset(buf, 0x00, ssize);
		rc = disk_access_read("RAM", buf, 10, 1);
		if (rc) {
			LOG_DBG("usb LBA10 readback failed: %d", rc);
			return rc;
		}
		/* Optional debug: usb LBA10 readback[0]=0x%02x */
	}

	rc = fs_mount(&mnt);
	if (rc != 0) {
		LOG_DBG("usb fs_mount failed: %d, try mkfs", rc);
		rc = fs_mkfs(FS_FATFS, (uintptr_t)mnt.storage_dev, NULL, 0);
		if (rc != 0) {
			LOG_DBG("usb fs_mkfs failed: %d", rc);
			return rc;
		}
		rc = fs_mount(&mnt);
		if (rc != 0) {
			LOG_DBG("usb fs_mount after mkfs failed: %d", rc);
			return rc;
		}
	}

	usb_mounted = true;
	active_mnt = RAM_MNT_POINT;
	LOG_INF("USB disk ready");
	return 0;
}

static void fs_self_test(void)
{
	int rc;
	struct fs_file_t file;
	char readbuf[32] = {0};
	char path[32];

	fs_file_t_init(&file);

	snprintk(path, sizeof(path), "%s/test.txt", active_mnt);

	rc = fs_open(&file, path, FS_O_CREATE | FS_O_WRITE);
	if (rc != 0) {
		LOG_ERR("fs_open write failed: %d", rc);
		return;
	}
	rc = fs_write(&file, "Hello MSC USB\n", 14);
	if (rc < 0) {
		LOG_ERR("fs_write failed: %d", rc);
		fs_close(&file);
		return;
	}
	fs_close(&file);

	rc = fs_open(&file, path, FS_O_READ);
	if (rc != 0) {
		LOG_ERR("fs_open read failed: %d", rc);
		return;
	}
	rc = fs_read(&file, readbuf, sizeof(readbuf) - 1);
	if (rc < 0) {
		LOG_ERR("fs_read failed: %d", rc);
		fs_close(&file);
		return;
	}
	fs_close(&file);

	LOG_INF("Read back: %s", readbuf);
}

/* --- MyOS tasks ------------------------------------------------------------ */

static void task_heartbeat(void *arg)
{
	ARG_UNUSED(arg);
	static uint32_t counter;

	printk("MyOS heartbeat %u\n", counter++);
	myos_sleep_ms(1000);
}

static void task_fs_demo(void *arg)
{
	ARG_UNUSED(arg);

	if (msc_host.ready && usb_mounted) {
		fs_self_test();
	}
	myos_sleep_ms(2000);
}

static void task_blink(void *arg)
{
	ARG_UNUSED(arg);
	if (led_ready) {
		int rc = gpio_pin_toggle_dt(&led0);
		if (rc) {
			LOG_ERR("Blink toggle failed: %d", rc);
		} else {
			LOG_INF("Blink toggle");
		}
	}
	myos_sleep_ms(500);
}

static void task_rt_monitor(void *arg)
{
	ARG_UNUSED(arg);
	/* Measure sleep(1ms) jitter */
	uint64_t t0 = myos_port_now_us();
	myos_sleep_ms(1);
	uint64_t t1 = myos_port_now_us();
	uint64_t actual_us = (t1 >= t0) ? (t1 - t0) : 0;
	uint64_t target_us = 1000;
	uint64_t err_us = (actual_us > target_us) ? (actual_us - target_us) : (target_us - actual_us);
	rt_stats_add_sleep_err(err_us);

	/* Measure simple disk I/O on RAM disk if available */
	static uint8_t buf[512];
	if (usb_mounted) {
		uint64_t start = myos_port_now_us();
		int rc = disk_access_read("RAM", buf, 0, 1);
		if (rc == 0) {
			uint64_t end = myos_port_now_us();
			rt_stats.disk_read_us = end - start;
		}

		start = myos_port_now_us();
		rc = disk_access_write("RAM", buf, 0, 1);
		if (rc == 0) {
			uint64_t end = myos_port_now_us();
			rt_stats.disk_write_us = end - start;
		}
	}

	myos_sleep_ms(1000);
}

static void process_events(void)
{
	struct myos_event ev;

	while (myos_evtq_pop(&ev) == 0) {
		switch (ev.type) {
	case MYOS_EV_UART_RX:
		/* Acknowledge so ISR can send next event */
		uart_evt_pending = false;
		break;
	case MYOS_EV_TIMER: {
		uint64_t now = myos_port_now_us();
		uint64_t delta = (now >= rt_last_timer_isr_us) ? (now - rt_last_timer_isr_us) : 0;
		rt_stats_add_isr2task(delta);
		break;
	}
	case MYOS_EV_GPIO_TOGGLE:
		LOG_INF("GPIO toggle event");
		break;
	default:
		break;
		}
	}
}

static void task_event_loop(void *arg)
{
	ARG_UNUSED(arg);

	process_events();
	myos_sleep_ms(10);
}

/* Command parser task: reads UART ring, builds line, executes simple commands. */
static void task_uart_cmd(void *arg)
{
	ARG_UNUSED(arg);
	static char line[64];
	static size_t len;
	uint8_t c;
	bool got = false;

	while (ring_buf_get(&uart_ring, &c, 1) == 1) {
		got = true;
		if (c == '\n' || c == '\r') {
			if (len > 0) {
				line[len] = '\0';
				LOG_INF("CMD: %s", line);
				/* Simple commands */
				if (!strcmp(line, "stat")) {
					for (int i = 0; i < 8; i++) {
						struct myos_task_info info;
						if (myos_get_task_info(i, &info) == 0) {
							const char *state = "unk";
			if (info.state == 0) state = "unused";
			else if (info.state == 1) state = "ready";
			else if (info.state == 2) state = "sleep";
			else if (info.state == 3) state = "blocked";
			else if (info.state == 4) state = "exit";
			printk("task %d pri=%u state=%s runs=%u\n",
			       i, info.priority, state, info.run_count);
						}
					}
				} else if (!strcmp(line, "blink on")) {
					myos_task_enable(2); /* blink task id */
				} else if (!strcmp(line, "blink off")) {
					myos_task_disable(2);
				} else if (!strcmp(line, "heap")) {
					struct myos_heap_info hi;
					myos_heap_stats(&hi);
					printk("heap: total=%u used=%u free=%u largest=%u blocks=%u\n",
					       (unsigned)hi.total, (unsigned)hi.used,
					       (unsigned)hi.free_bytes, (unsigned)hi.largest_free,
					       (unsigned)hi.free_blocks);
				} else if (!strcmp(line, "evt")) {
					uint16_t depth, maxd;
					uint32_t drops;
					myos_evtq_stats(&depth, &maxd, &drops);
					size_t space = ring_buf_space_get(&uart_ring);
					size_t cap = ring_buf_capacity_get(&uart_ring);
					printk("evt: depth=%u max=%u drops=%u uart_buf_used=%u/%u\n",
					       depth, maxd, drops,
					       (unsigned)(cap - space), (unsigned)cap);
				} else if (!strcmp(line, "fs")) {
					struct fs_statvfs sbuf;
					int rc = fs_statvfs(active_mnt, &sbuf);
					if (rc == 0) {
						unsigned long total = (unsigned long)sbuf.f_blocks * sbuf.f_frsize;
						unsigned long freeb = (unsigned long)sbuf.f_bfree * sbuf.f_frsize;
						printk("fs: total=%lu free=%lu\n", total, freeb);
					} else {
						printk("fs_statvfs err %d\n", rc);
					}
				} else if (!strcmp(line, "rt")) {
					uint64_t avg_isr = rt_stats.isr2task_samples ?
						rt_stats.isr2task_sum_us / rt_stats.isr2task_samples : 0;
					uint64_t avg_sleep = rt_stats.sleep1_samples ?
						rt_stats.sleep1_err_sum_us / rt_stats.sleep1_samples : 0;
					printk("rt: isr->task max=%llu us avg=%llu us samples=%u\n",
					       (unsigned long long)rt_stats.isr2task_max_us,
					       (unsigned long long)avg_isr,
					       (unsigned)rt_stats.isr2task_samples);
					printk("rt: sleep1ms err max=%llu us avg=%llu us samples=%u\n",
					       (unsigned long long)rt_stats.sleep1_err_max_us,
					       (unsigned long long)avg_sleep,
					       (unsigned)rt_stats.sleep1_samples);
					printk("rt: disk rd=%llu us wr=%llu us\n",
					       (unsigned long long)rt_stats.disk_read_us,
					       (unsigned long long)rt_stats.disk_write_us);
				} else if (!strcmp(line, "help")) {
					printk("cmds: stat|heap|evt|fs|rt|blink on|blink off|help\n");
				}
				len = 0;
			}
		} else if (len < sizeof(line) - 1) {
			line[len++] = (char)c;
		}
	}

	/* If data arrived but no newline yet, yield briefly */
	if (!got) {
		myos_sleep_ms(20);
	} else {
		myos_yield();
	}
}

int main(void)
{
	printk("*** Booting OS build ***\n");
	printk("Contest baseline: hello from MyOS on QEMU x86_64\n");

	/* For now, skip unstable host MSC and mount RAM disk but expose as /USB: */
	if (mount_ram_fallback() == 0) {
		printk("USB disk ready\n");
	} else {
		printk("USB disk not ready\n");
	}

	/* Start a periodic timer to measure ISR->task latency */
	k_timer_init(&rt_timer, rt_timer_expiry, NULL);
	k_timer_start(&rt_timer, K_MSEC(10), K_MSEC(10));

	if (uart_setup() != 0) {
		printk("UART setup failed\n");
	}
	if (gpio_setup() != 0) {
		printk("GPIO setup failed\n");
	}

	/* Initialize and start MyOS cooperative scheduler */
	myos_init();
	myos_evtq_init();
	myos_task_create(task_heartbeat, NULL, 2);  /* id 0 */
	myos_task_create(task_fs_demo, NULL, 1);    /* id 1 */
	myos_task_create(task_blink, NULL, 2);      /* id 2 */
	myos_task_create(task_event_loop, NULL, 3); /* id 3 */
	myos_task_create(task_uart_cmd, NULL, 3);   /* id 4 */
	myos_task_create(task_rt_monitor, NULL, 2); /* id 5 */
	/* Optional sync/soft-timer self-test */
	sync_test_init();
	myos_run();
}
