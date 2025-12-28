#include "myos_disk.h"
#include "myos.h"
#include <string.h>

#define MAX_DEVS 4

struct dev_entry {
	char name[8];
	const struct myos_block_dev *dev;
};

static struct dev_entry devs[MAX_DEVS];

int myos_block_dev_register(const char *name, const struct myos_block_dev *dev)
{
	if (!name || !dev) {
		return -1;
	}
	for (int i = 0; i < MAX_DEVS; i++) {
		if (devs[i].dev == NULL) {
			strncpy(devs[i].name, name, sizeof(devs[i].name) - 1);
			devs[i].name[sizeof(devs[i].name) - 1] = '\0';
			devs[i].dev = dev;
			return 0;
		}
	}
	return -1;
}

const struct myos_block_dev *myos_block_dev_get(const char *name)
{
	for (int i = 0; i < MAX_DEVS; i++) {
		if (devs[i].dev && strncmp(devs[i].name, name, sizeof(devs[i].name)) == 0) {
			return devs[i].dev;
		}
	}
	return NULL;
}

