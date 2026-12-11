CC ?= gcc
CFLAGS := -std=gnu11 -O2 -g -Wall -Wextra -Werror -Wno-unused-function -Wno-unused-parameter -pthread
ASAN_FLAGS := -fsanitize=address,undefined -fno-omit-frame-pointer

STUB_DIR := .stub_inc
STUB_HEADERS := \
	linux/bitfield.h linux/clk.h linux/debugfs.h linux/delay.h \
	linux/dma-mapping.h linux/iopoll.h linux/mmc/card.h linux/mmc/core.h \
	linux/mmc/host.h linux/mmc/mmc.h linux/module.h linux/mutex.h \
	linux/of.h linux/platform_device.h linux/regulator/consumer.h \
	linux/reset.h linux/scatterlist.h linux/seq_file.h linux/sizes.h \
	linux/workqueue.h asm/barrier.h soc/realtek/rtd129x-rbus-guard.h

.PHONY: all test clean

all: test_rtkemmc

$(STUB_DIR)/.stamp:
	@mkdir -p $(STUB_DIR)/linux/mmc $(STUB_DIR)/linux/regulator $(STUB_DIR)/asm $(STUB_DIR)/soc/realtek
	@for h in $(STUB_HEADERS); do : > "$(STUB_DIR)/$$h"; done
	@touch $@

test_rtkemmc: test_rtkemmc.c mock_kernel.h ../../kernel/drivers/mmc/host/rtkemmc-quastation.c $(STUB_DIR)/.stamp
	$(CC) $(CFLAGS) $(ASAN_FLAGS) -I$(STUB_DIR) -I. -o $@ test_rtkemmc.c

test: test_rtkemmc
	./test_rtkemmc

clean:
	rm -rf test_rtkemmc $(STUB_DIR)
