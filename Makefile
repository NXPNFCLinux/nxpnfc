#
# Makefile for the kernel nfc device drivers.
# Building I2C version only for aarch64
#

KDIR := /lib/modules/$(shell uname -r)/build
PWD := $(shell pwd)

all: modules

modules:
	$(MAKE) -C $(KDIR) M=$(PWD) modules

clean:
	$(MAKE) -C $(KDIR) M=$(PWD) clean

install:
	$(MAKE) -C $(KDIR) M=$(PWD) modules_install

# Module configuration
obj-m += nxpnfc_i2c.o
nxpnfc_i2c-objs := nfc/common.o nfc/i2c_drv.o

# Enable I2C configuration
ccflags-y += -DCONFIG_NXP_NFC_I2C=1
ccflags-y += -Infc/
