#pragma once

#ifdef __cplusplus
#include <cstdint>
#endif /* #ifdef __cplusplus */

#ifdef __cplusplus
extern "C" {
#endif /* #ifdef __cplusplus */
    void qno_tim2_overflow(void);
#ifdef __cplusplus
}
#endif /* #ifdef __cplusplus */


#ifdef __cplusplus 
//time based operations
namespace QNO::Time {
    struct DateTime {
        uint8_t year; //20XX up to 2099
        uint8_t month; //1-12
        uint8_t day; //1-31
        uint8_t hour; //0-23
        uint8_t minute; //0-59
        uint8_t second; //0-59
        uint32_t milliseconds; //0-999
        uint8_t weekday; //1-7
    };

    void init(); //initializes internal RTC mutex (called by qno_boot)

    uint64_t millis(); //number of milliseconds since the program started
    uint64_t micros(); //number of microseconds since the program started

    bool isRTCValid(); //whether the rtc was working during low power 
    bool setRTC(const DateTime&); //set the rtc date and time
    DateTime getRTC(); //get current rtc date and time
}
#endif /* #ifdef __cplusplus */