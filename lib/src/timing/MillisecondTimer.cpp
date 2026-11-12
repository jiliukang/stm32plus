/*
 * This file is a part of the open source stm32plus library.
 * Copyright (c) 2011,2012,2013,2014 Andy Brown <www.andybrown.me.uk>
 * Please see website for licensing terms.
 */

#include "config/stm32plus.h"
#include "timing/MillisecondTimer.h"

#ifdef USER_THREADX
#    include "tx_api.h"
#    include "tx_thread.h"

extern volatile unsigned long _tx_thread_system_state;
#endif

namespace stm32plus {
    volatile uint32_t MillisecondTimer::_counter;


    /**
     * Initialise SysTick to tick at 1ms by initialising it with SystemCoreClock/1000.
     */

    void MillisecondTimer::initialise() {
#ifndef USER_THREADX
        _counter = 0;
        SysTick_Config(SystemCoreClock / 1000);


#else
        timer.TimerInterruptEventSender.insertSubscriber(
            TimerInterruptEventSourceSlot::bind(MillisecondTimer::onInterrupt)
        );

        timer.setTimeBaseByFrequency(50000, 49, TIM_CounterMode_CenterAligned3);
        /*
         * Enable just the Update interrupt, clearing any spurious pending flag first
         */

        timer.clearPendingInterruptsFlag(TIM_IT_Update);
        timer.enableInterrupts(TIM_IT_Update);
        /*
         * Start the timer
         */
        timer.enablePeripheral();
#endif
    }


    /**
     * Delay for given time. Waits for the current value of the systick counter to reach a target.
     * @param millis The amount of time to wait.
     */

    void MillisecondTimer::delay(uint32_t millis) {
        uint32_t target;
#ifdef USER_THREADX
        if (_tx_thread_system_state == 0) {
            target = _tx_time_get() + millis;
            while (_tx_time_get() < target);
        } else {
            target = _counter + millis;
            while (_counter < target);
        }
#else
        target = _counter + millis;
        while (_counter < target);

#endif
    }

    // TX_THREAD_GET_SYSTEM_STATE

#ifdef USER_THREADX
    uint32_t MillisecondTimer::millis() {
        if (_tx_thread_system_state == 0) {
            // ThreadX Configure SysTick for 100Hz clock,need to be multiplied by 10
            return ((uint32_t) _tx_time_get()) * 10;
        } else
            return _counter;
        return 0;
    }

    void MillisecondTimer::onInterrupt(TimerEventType tet, uint8_t /* timerNumber */) {
        if (tet == TimerEventType::EVENT_UPDATE) {
            stm32plus::MillisecondTimer::_counter += 1;
        }
    }
#endif
}

#ifdef USER_THREADX


/**
 * SysTick interrupt handler
 */

// extern "C" {
//   void __attribute__ ((interrupt("IRQ"))) SysTick_Handler() {
//     stm32plus::MillisecondTimer::_counter++;
//   }
// }
#endif
