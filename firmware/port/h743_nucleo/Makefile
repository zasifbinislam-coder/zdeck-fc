# Flight controller on ChibiOS for STM32H743 (Nucleo-H743ZI bring-up board).
#   make            -> build/fc.elf, build/fc.bin   (needs arm-none-eabi-gcc on PATH, or TOOLCHAIN=)
# Paths are relative on purpose: the project folder name contains a space, which make cannot quote.

TOOLCHAIN ?= ../../../ext/arm-gnu-toolchain/bin/

USE_OPT        = -O2 -ggdb -fomit-frame-pointer -falign-functions=16 -fno-math-errno
USE_COPT       = -std=gnu11
USE_CPPOPT     = -fno-rtti
USE_LINK_GC    = yes
USE_LDOPT      =
USE_LTO        = no
USE_VERBOSE_COMPILE = no
USE_SMART_BUILD = yes
USE_PROCESS_STACKSIZE    = 0x800
USE_EXCEPTIONS_STACKSIZE = 0x800
USE_FPU        = hard
USE_FPU_OPT    = -mfloat-abi=$(USE_FPU) -mfpu=fpv5-d16

PROJECT  = fc
MCU      = cortex-m7
CHIBIOS  := ../../../ext/ChibiOS
CONFDIR  := ./cfg
BUILDDIR := ./build
DEPDIR   := ./.dep
FW       := ../..

include $(CHIBIOS)/os/license/license.mk
include $(CHIBIOS)/os/common/startup/ARMCMx/compilers/GCC/mk/startup_stm32h7xx.mk
include $(CHIBIOS)/os/hal/hal.mk
include $(CHIBIOS)/os/hal/ports/STM32/STM32H7xx/platform.mk
include $(CHIBIOS)/os/hal/boards/ST_NUCLEO144_H743ZI/board.mk
include $(CHIBIOS)/os/hal/osal/rt-nil/osal.mk
include $(CHIBIOS)/os/rt/rt.mk
include $(CHIBIOS)/os/common/ports/ARMv7-M/compilers/GCC/mk/port.mk
include $(CHIBIOS)/tools/mk/autobuild.mk
include $(CHIBIOS)/os/various/fatfs_bindings/fatfs.mk
include $(CHIBIOS)/os/hal/lib/streams/streams.mk

LDSCRIPT = $(STARTUPLD)/STM32H743xI.ld

FCSRC = $(wildcard $(FW)/core/*.c) $(wildcard $(FW)/drivers/*.c) \
        $(wildcard $(FW)/link/*.c) $(wildcard $(FW)/log/*.c)

CSRC    = $(ALLCSRC) $(FCSRC) main.c syscalls.c
CPPSRC  = $(ALLCPPSRC)
ASMSRC  = $(ALLASMSRC)
ASMXSRC = $(ALLXASMSRC)
INCDIR  = $(CONFDIR) $(ALLINC) $(FW)/core $(FW)/drivers $(FW)/link $(FW)/log

CWARN   = -Wall -Wextra -Wundef
CPPWARN = -Wall -Wextra -Wundef

UDEFS   = -DFC_WATCHDOG=0
UADEFS  =
UINCDIR =
ULIBDIR =
ULIBS   = -lm

RULESPATH = $(CHIBIOS)/os/common/startup/ARMCMx/compilers/GCC/mk
include $(RULESPATH)/arm-none-eabi.mk
TRGT = $(TOOLCHAIN)arm-none-eabi-
include $(RULESPATH)/rules.mk
