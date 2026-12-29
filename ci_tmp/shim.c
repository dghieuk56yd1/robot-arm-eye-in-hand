/* The virtual camera does not say that its picture rate can be set, every USB camera does. */
#define _GNU_SOURCE
#include <linux/videodev2.h>
#include <stdarg.h>
#include <sys/syscall.h>
#include <unistd.h>
int ioctl(int fd, unsigned long r, ...) {
  va_list a; va_start(a, r); void *p = va_arg(a, void *); va_end(a);
  int k = syscall(SYS_ioctl, fd, r, p);
  if (!k && (r & 0xffffffff) == VIDIOC_G_PARM) ((struct v4l2_streamparm *)p)->parm.capture.capability |= V4L2_CAP_TIMEPERFRAME;
  return k;
}
