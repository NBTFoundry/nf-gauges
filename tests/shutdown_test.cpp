// SPDX-License-Identifier: MPL-2.0
// Exercise the real worker's shutdown policy with a deliberately held thread.
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "dme.hpp"
#include "nbt/app/clock.hpp"

static sem_t gate;
static bool hold_worker, fail_create, fail_wait;
static void* (*worker_entry)(void*);
static void* worker_arg;

extern "C" int __real_pthread_create(pthread_t*, const pthread_attr_t*, void* (*)(void*), void*);
extern "C" int __real_pthread_cond_timedwait(pthread_cond_t*, pthread_mutex_t*, const timespec*);
extern "C" int __real_clock_gettime(clockid_t, timespec*);

static void* held_entry(void*) {
  while (sem_wait(&gate) != 0) assert(errno == EINTR);
  return worker_entry(worker_arg);
}
extern "C" int __wrap_pthread_create(pthread_t* t, const pthread_attr_t* attr,
                                      void* (*entry)(void*), void* arg) {
  if (fail_create) return EAGAIN;
  if (!hold_worker) return __real_pthread_create(t, attr, entry, arg);
  worker_entry = entry;
  worker_arg = arg;
  return __real_pthread_create(t, attr, held_entry, NULL);
}
extern "C" int __wrap_pthread_cond_timedwait(pthread_cond_t* c, pthread_mutex_t* m,
                                              const timespec* until) {
  return fail_wait ? EINVAL : __real_pthread_cond_timedwait(c, m, until);
}
extern "C" int __wrap_clock_gettime(clockid_t clock, timespec* ts) {
  const int result = __real_clock_gettime(clock, ts);
  // Simulate a wall-clock rollback between taking the deadline and waiting.
  if (!result && clock == CLOCK_REALTIME) ts->tv_sec += 3;
  return result;
}

int main() {
  int fd[2];
  assert(socketpair(AF_UNIX, SOCK_DGRAM, 0, fd) == 0);
  assert(dup2(fd[0], 10) == 10);
  setenv("NBT_DIAG_FD", "10", 1);
  assert(sem_init(&gate, 0, 0) == 0);
  {
    gauges::Store store;
    gauges::Dme worker(&store);
    worker.set_enabled(false);
    assert(worker.stop(30));
    fail_create = true;
    assert(!worker.start(NULL, NULL, 0));
    fail_create = false;
    for (unsigned cycle = 0; cycle < 3; ++cycle) {
      hold_worker = true;
      assert(worker.start(NULL, NULL, 0));
      fail_wait = cycle == 1;
      const unsigned budget = cycle == 2 ? 300 : 30;
      const uint64_t before = nbt::app::monotonic_ms();
      assert(!worker.stop(budget));
      const uint64_t elapsed = nbt::app::monotonic_ms() - before;
      assert(elapsed < 800 && (fail_wait || elapsed + 10 >= budget));
      fail_wait = false;
      // A failed bounded stop must leave the worker's state alive.
      gauges::DmeStatus status;
      worker.status(&status);
      assert(sem_post(&gate) == 0);
      assert(worker.stop()); // Legacy wait-until-joined mode, then restart.
      hold_worker = false;
      assert(worker.start(NULL, NULL, 0));
      assert(worker.stop(1200));
    }
  }
  sem_destroy(&gate);
  close(10);
  close(fd[0]);
  close(fd[1]);
  puts("worker shutdown: monotonic timeout, wait error, creation failure and restart passed");
}
