# Out-of-tree build for lme2510_dtmb (used directly and by DKMS)
obj-m += lme2510_dtmb.o

KVERSION ?= $(shell uname -r)
KDIR ?= /lib/modules/$(KVERSION)/build
LME_DTMB_VERSION ?= $(shell cat $(src)/VERSION 2>/dev/null || cat $(src)/../VERSION 2>/dev/null || echo dev)
ccflags-y += -DLME_DTMB_VERSION=\"$(LME_DTMB_VERSION)\"

all:
	$(MAKE) -C $(KDIR) M=$(CURDIR) modules

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
