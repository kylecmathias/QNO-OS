#include "qno_lock.hpp"

namespace QNO {
    void Mutex::init() {

    }

    bool lock(int32_t timeout = WAIT_FOREVER) {

    }

    bool unlock() {

    }

    Mutex::~Mutex() {

    }



    Semaphore::~Semaphore() {

    }

    void Semaphore::init(uint32_t max_count = 1, uint32_t initial_count = 0) {

    }

    bool Semaphore::wait(int32_t timeout = WAIT_FOREVER) {

    }

    bool Semaphore::post() {

    }

    bool Semaphore::postFromISR() {

    }
}