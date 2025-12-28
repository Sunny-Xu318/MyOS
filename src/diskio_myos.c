#include "myos_disk.h"
#include "myos_sync.h"
#include "myos.h"
#include <ff.h>
#include <diskio.h>
#include <zephyr/sys/util.h>

static const struct myos_block_dev *dev;
static struct myos_mutex disk_lock;

DSTATUS disk_initialize(BYTE pdrv)
{
	ARG_UNUSED(pdrv);
	if (!dev) {
		dev = myos_block_dev_get("MYRAM");
	}
	if (!dev) {
		return STA_NOINIT;
	}
	if (dev->init && dev->init() != 0) {
		return STA_NOINIT;
	}
	myos_mutex_init(&disk_lock);
	return 0;
}

DSTATUS disk_status(BYTE pdrv)
{
	ARG_UNUSED(pdrv);
	return 0;
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, LBA_t sector, UINT count)
{
	ARG_UNUSED(pdrv);
	if (!dev || !dev->read) {
		return RES_PARERR;
	}
	if (myos_mutex_lock(&disk_lock, 1000) != 0) {
		return RES_ERROR;
	}
	int rc = dev->read(sector, count, buff);
	myos_mutex_unlock(&disk_lock);
	return rc == 0 ? RES_OK : RES_ERROR;
}

DRESULT disk_write(BYTE pdrv, const BYTE *buff, LBA_t sector, UINT count)
{
	ARG_UNUSED(pdrv);
	if (!dev || !dev->write) {
		return RES_PARERR;
	}
	if (myos_mutex_lock(&disk_lock, 1000) != 0) {
		return RES_ERROR;
	}
	int rc = dev->write(sector, count, buff);
	myos_mutex_unlock(&disk_lock);
	return rc == 0 ? RES_OK : RES_ERROR;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
	ARG_UNUSED(pdrv);
	if (!dev) {
		return RES_PARERR;
	}
	if (cmd == CTRL_SYNC) {
		return RES_OK;
	}
	if (dev->ioctl && dev->ioctl(cmd, buff) == 0) {
		return RES_OK;
	}
	return RES_ERROR;
}

DWORD get_fattime(void)
{
	return 0;
}
