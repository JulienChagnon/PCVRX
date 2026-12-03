/* libusb build configuration for Linux (glibc), used in place of the one
 * autotools would generate. Based on libusb's android/config.h (LGPL-2.1+):
 * the same POSIX settings, without Android's system log, with eventfd and
 * timerfd (glibc has both). Hotplug uses the netlink backend, so libudev is
 * not needed. */
#define DEFAULT_VISIBILITY __attribute__ ((visibility ("default")))
#define ENABLE_LOGGING 1
#define HAVE_ASM_TYPES_H 1
#define HAVE_CLOCK_GETTIME 1
#define HAVE_EVENTFD 1
#define HAVE_TIMERFD 1
#define HAVE_NFDS_T 1
#define HAVE_PIPE2 1
#define HAVE_SYS_TIME_H 1
#define PLATFORM_POSIX 1
#define PRINTF_FORMAT(a, b) __attribute__ ((__format__ (__printf__, a, b)))
#ifndef _GNU_SOURCE
#define _GNU_SOURCE 1
#endif
