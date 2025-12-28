#pragma once

#include <stdint.h>

struct myos_block_dev {
	int (*init)(void);
	int (*read)(uint32_t lba, uint32_t cnt, uint8_t *buf);
	int (*write)(uint32_t lba, uint32_t cnt, const uint8_t *buf);
	int (*ioctl)(uint8_t cmd, void *arg);
};

int myos_block_dev_register(const char *name, const struct myos_block_dev *dev);
const struct myos_block_dev *myos_block_dev_get(const char *name);

