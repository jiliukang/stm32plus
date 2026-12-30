/*
 * This file is a part of the open source stm32plus library.
 * Copyright (c) 2011,2012,2013,2014 Andy Brown <www.andybrown.me.uk>
 * Please see website for licensing terms.
 */

#include "config/stm32plus.h"

#if defined(STM32PLUS_F4)

#include "config/i2c.h"


using namespace stm32plus;


// static initialisers for the hack that forces the IRQ handlers to be linked

template<>
I2CInterruptFeatureEnabler<3>::FPTR I2CInterruptFeatureEnabler<3>::_forceLinkage = nullptr;
template<>
I2CEventSource *I2CInterruptFeature<3>::_i2cInstance = nullptr;


struct I2cIrqSnapshot {
    uint16_t sr1;
    uint16_t cr2;

    // 构造时仅读取一次 SR1 和 CR2，绝不触碰 SR2
    explicit I2cIrqSnapshot(const I2C_TypeDef* i2c) noexcept
        : sr1(i2c->SR1), cr2(i2c->CR2) {}

    // 1. 仅依赖 ITEVTEN 的事件（SB, ADDR, ADD10, STOPF, BTF）
    [[nodiscard]] bool hasEvent(uint16_t sr1Flag) const noexcept {
        return ((cr2 & I2C_CR2_ITEVTEN) != 0) && ((sr1 & sr1Flag) != 0);
    }

    // 2. 严格遵循参考手册表105：必须同时满足 ITEVTEN 和 ITBUFEN（TXE, RXNE）
    [[nodiscard]] bool hasBufferEvent(uint16_t sr1Flag) const noexcept {
        constexpr uint16_t bufMask = I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN;
        return ((cr2 & bufMask) == bufMask) && ((sr1 & sr1Flag) != 0);
    }

    // 3. 仅依赖 ITERREN 的错误事件（BERR, ARLO, AF, OVR, PECERR, TIMEOUT, SMBALERT）
    [[nodiscard]] bool hasError(uint16_t sr1Flag) const noexcept {
        return ((cr2 & I2C_CR2_ITERREN) != 0) && ((sr1 & sr1Flag) != 0);
    }
};

extern "C" {
#if defined(USE_I2C3_INTERRUPT)
 void __attribute__ ((interrupt("IRQ"))) I2C3_EV_IRQHandler(void) {
      // 仅读取一次 SR1 和 CR2
      const I2cIrqSnapshot irq(I2C3);
      auto* sender = &I2CInterruptFeature<3>::_i2cInstance->I2CInterruptEventSender;

      // 1. 起始位已发送 (EV5)
      if (irq.hasEvent(I2C_SR1_SB)) {
        sender->raiseEvent(I2CEventType::EVENT_START_BIT_SENT);
      }
      // 2. 从机地址已应答 (EV6) —— 注意：SR2 留给上层回调根据读写模式决定何时读取清除
      else if (irq.hasEvent(I2C_SR1_ADDR)) {
        sender->raiseEvent(I2CEventType::EVENT_ADDRESS_SENT);
      }
      // 3. 接收缓冲区非空 (RXNE) —— 必须排在 BTF 之前，且严格检查 ITBUFEN
      else if (irq.hasBufferEvent(I2C_SR1_RXNE)) {
        sender->raiseEvent(I2CEventType::EVENT_RECEIVE);
      }
      // 4. 字节传输结束 (BTF)
      else if (irq.hasEvent(I2C_SR1_BTF)) {
        sender->raiseEvent(I2CEventType::EVENT_BYTE_TRANSFER_SENT);
      }
      // 5. 停止位接收 (仅从机模式有效)
      else if (irq.hasEvent(I2C_SR1_STOPF)) {
        sender->raiseEvent(I2CEventType::EVENT_STOP_BIT_RECEIVED);
      }
      // 6. 10位地址头发送
      else if (irq.hasEvent(I2C_SR1_ADD10)) {
        sender->raiseEvent(I2CEventType::EVENT_10_BIT_HEADER_SENT);
      }
      // 7. 发送缓冲区空 (TXE) —— 排在最后，且严格检查 ITBUFEN，彻底避免抢占 ADDR/BTF
      else if (irq.hasBufferEvent(I2C_SR1_TXE)) {
        sender->raiseEvent(I2CEventType::EVENT_READY_TO_TRANSMIT);
      }

      __DSB();
    }



#endif
}

#endif // STM32PLUS_F4
