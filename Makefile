// MotionSpoof —— CoreMotion 注入
// 仅注入到 X（com.atebits.Tweetie2），不做全局注入

ARCHS = arm64 arm64e
TARGET = iphone:clang:latest:15.0
INSTALL_TARGET_PROCESSES = Twitter

# 无根（rootless）越狱：装到 /var/jb 下
# roothide 越狱：改成 roothide
THEOS_PACKAGE_SCHEME = rootless

include $(THEOS)/makefiles/common.mk

TWEAK_NAME = MotionSpoof
MotionSpoof_FILES = MotionTweak.xm MotionEngine.m
MotionSpoof_CFLAGS = -fobjc-arc -Wno-unused-variable
MotionSpoof_FRAMEWORKS = Foundation UIKit CoreMotion
MotionSpoof_PRIVATE_FRAMEWORKS =

include $(THEOS_MAKE_PATH)/tweak.mk
