#pragma once

#ifdef __linux__
#include <cstdio>
#include <pthread.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace ego {

// Linux 的线程名最多 15 字节。记录入口 TID，以区分继承相同名称的库线程。
template <unsigned N>
inline void nameThread(const char (&name)[N]) {
  static_assert(N <= 16, "Linux thread name too long");
#ifdef __linux__
  const int error = pthread_setname_np(pthread_self(), name);
  std::fprintf(stderr, "THREAD_NAME tid=%ld name=%s error=%d\n",
               ::syscall(SYS_gettid), name, error);
#else
  (void)name;
#endif
}

}  // namespace ego
