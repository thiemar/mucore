// ESP32-C3 clock configuration: 40 MHz XTAL + 480 MHz BBPLL -> 160 MHz CPU /
// 80 MHz APB (or 80 MHz CPU / 80 MHz APB, or 40 MHz XTAL).
#include "mucore/arch/riscv32/mmio.hpp"
#include "mucore/chip/esp32c3/chip.hpp"
#include "soc/regi2c_bbpll.h"
#include "soc/regi2c_defs.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/system_reg.h"

extern "C" {
void ets_update_cpu_frequency(uint32_t ticks_per_us);
void rom_i2c_writeReg(uint8_t block, uint8_t host_id, uint8_t reg_add,
                      uint8_t data);
void rom_i2c_writeReg_Mask(uint8_t block, uint8_t host_id, uint8_t reg_add,
                           uint8_t msb, uint8_t lsb, uint8_t data);
}

namespace mucore::esp32c3::clock {

namespace {

uint32_t g_xtal_hz = 40000000U;
uint32_t g_cpu_hz = 40000000U;
uint32_t g_apb_hz = 40000000U;

void configure_bbpll_480m_from_40m() {
  // Power up BBPLL and internal analog I2C path.
  mmio::clear_bits(RTC_CNTL_OPTIONS0_REG, RTC_CNTL_BB_I2C_FORCE_PD |
                                              RTC_CNTL_BBPLL_FORCE_PD |
                                              RTC_CNTL_BBPLL_I2C_FORCE_PD);
  mmio::clear_bits(ANA_CONFIG_REG, ANA_I2C_BBPLL_M);

  // Select 480 MHz PLL in digital clock control.
  MUCORE_REG_SET_FIELD(SYSTEM_CPU_PER_CONF_REG, SYSTEM_PLL_FREQ_SEL, 1U);

  // Start BBPLL analog calibration.
  mmio::clear_bits(I2C_MST_ANA_CONF0_REG, I2C_MST_BBPLL_STOP_FORCE_HIGH);
  mmio::set_bits(I2C_MST_ANA_CONF0_REG, I2C_MST_BBPLL_STOP_FORCE_LOW);

  // Analog BBPLL divider/bias configuration for 40 MHz XTAL -> 480 MHz PLL.
  constexpr uint8_t kDivRef = 0U;
  constexpr uint8_t kDiv70 = 8U;
  constexpr uint8_t kDr1 = 0U;
  constexpr uint8_t kDr3 = 0U;
  constexpr uint8_t kDchgp = 5U;
  constexpr uint8_t kDcur = 3U;
  constexpr uint8_t kDbias = 2U;

  rom_i2c_writeReg(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_MODE_HF, 0x6BU);
  const uint8_t lref =
      static_cast<uint8_t>((kDchgp << I2C_BBPLL_OC_DCHGP_LSB) | kDivRef);
  const uint8_t dcur_val =
      static_cast<uint8_t>((2U << I2C_BBPLL_OC_DLREF_SEL_LSB) |
                           (1U << I2C_BBPLL_OC_DHREF_SEL_LSB) | kDcur);
  rom_i2c_writeReg(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_REF_DIV, lref);
  rom_i2c_writeReg(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DIV_7_0, kDiv70);
  rom_i2c_writeReg_Mask(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DR1,
                        I2C_BBPLL_OC_DR1_MSB, I2C_BBPLL_OC_DR1_LSB, kDr1);
  rom_i2c_writeReg_Mask(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DR3,
                        I2C_BBPLL_OC_DR3_MSB, I2C_BBPLL_OC_DR3_LSB, kDr3);
  rom_i2c_writeReg(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DCUR, dcur_val);
  rom_i2c_writeReg_Mask(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_VCO_DBIAS,
                        I2C_BBPLL_OC_VCO_DBIAS_MSB, I2C_BBPLL_OC_VCO_DBIAS_LSB,
                        kDbias);
  rom_i2c_writeReg_Mask(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DHREF_SEL,
                        I2C_BBPLL_OC_DHREF_SEL_MSB, I2C_BBPLL_OC_DHREF_SEL_LSB,
                        2U);
  rom_i2c_writeReg_Mask(I2C_BBPLL, I2C_BBPLL_HOSTID, I2C_BBPLL_OC_DLREF_SEL,
                        I2C_BBPLL_OC_DLREF_SEL_MSB, I2C_BBPLL_OC_DLREF_SEL_LSB,
                        1U);

  // Brief settle delay (~100 us at 40 MHz) for BBPLL calibration lock.
  for (volatile uint32_t i = 0; i < 4000U; i++) {
  }
}

}  // namespace

void init(const ClockConfig& cfg) {
  g_xtal_hz = cfg.xtal_mhz * 1000000U;

  if (cfg.cpu_mhz == 160U || cfg.cpu_mhz == 80U) {
    configure_bbpll_480m_from_40m();
    MUCORE_REG_SET_FIELD(SYSTEM_CPU_PER_CONF_REG, SYSTEM_CPUPERIOD_SEL,
                         cfg.cpu_mhz == 160U ? 1U : 0U);
    MUCORE_REG_SET_FIELD(SYSTEM_SYSCLK_CONF_REG, SYSTEM_SOC_CLK_SEL,
                         1U);  // PLL
    g_cpu_hz = cfg.cpu_mhz * 1000000U;
    g_apb_hz = 80000000U;
  } else {
    MUCORE_REG_SET_FIELD(SYSTEM_SYSCLK_CONF_REG, SYSTEM_PRE_DIV_CNT, 0U);
    MUCORE_REG_SET_FIELD(SYSTEM_SYSCLK_CONF_REG, SYSTEM_SOC_CLK_SEL,
                         0U);  // XTAL
    g_cpu_hz = g_xtal_hz;
    g_apb_hz = g_xtal_hz;
  }

  ets_update_cpu_frequency(g_cpu_hz / 1000000U);
}

uint32_t cpu_hz() { return g_cpu_hz; }
uint32_t apb_hz() { return g_apb_hz; }
uint32_t xtal_hz() { return g_xtal_hz; }

}  // namespace mucore::esp32c3::clock
