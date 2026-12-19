C_SOURCES = balancing.c ../../../src/balance_control.c
INCLUDE = -I../../../include
CFLAGS = -std=c11 -Wall -Wextra -Werror

ifndef WEBOTS_HOME
$(error Set WEBOTS_HOME to your Webots installation, or use python3 webots/run.py)
endif

empty :=
space := $(empty) $(empty)
WEBOTS_HOME_PATH := $(subst $(space),\ ,$(WEBOTS_HOME))
ifneq ($(wildcard $(WEBOTS_HOME_PATH)/Contents/Resources/Makefile.include),)
WEBOTS_HOME_PATH := $(WEBOTS_HOME_PATH)/Contents
endif
include $(WEBOTS_HOME_PATH)/resources/Makefile.include
