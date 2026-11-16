//! # Brownout detector (BOD)
//!
//! ## Overview
//!
//! The ESP32-C6 supervises its supply voltage with two brownout detector modes in `LP_ANA`:
//!
//! * mode0 compares the supply against a configurable threshold and, after a delay, resets either
//!   the whole chip or only the digital system. It can also power down the RF circuits and suspend
//!   flash access while the supply is low.
//! * mode1 is an analog chip reset with no configuration besides its enable.
//!
//! The ESP-IDF 2nd-stage bootloader arms mode1 on every boot, including deep-sleep wakes. A mode1
//! reset and a chip-level mode0 reset both report reset reason `0x01`, the same code as a power-on
//! reset. [`Brownout::apply_config`] therefore disarms mode1 before it arms mode0, the same
//! sequence ESP-IDF applications run at startup.
//!
//! The configuration lives in the LP domain and outlives the driver, so dropping a [`Brownout`]
//! leaves the detector armed.

use crate::{peripherals::LP_ANA, soc::regi2c};

/// The bit in `LP_ANA_FIB_ENABLE` that leaves mode1 under analog control while it is set.
const FIB_BOD_MODE1: u32 = 1 << 1;

/// The delay, in slow clock cycles, between the threshold being crossed and the reset.
const RESET_WAIT_CYCLES: u16 = 0x3ff;

/// The delay, in slow clock cycles, between the threshold being crossed and the interrupt.
const INTR_WAIT_CYCLES: u16 = 2;

/// The supply voltage below which the detector trips.
///
/// The voltages are the nominal ESP-IDF values for the ESP32-C6.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Threshold {
    /// 3.27 V.
    Level2 = 2,
    /// 3.10 V.
    Level3 = 3,
    /// 2.92 V.
    Level4 = 4,
    /// 2.76 V.
    Level5 = 5,
    /// 2.64 V.
    Level6 = 6,
    /// 2.51 V, the ESP-IDF default.
    #[default]
    Level7 = 7,
}

/// What the mode0 detector resets when it trips.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum ResetLevel {
    /// Reset the whole chip.
    ///
    /// The reset reason is `0x01`, which cannot be told apart from a power-on reset.
    Chip,
    /// Reset the digital system.
    ///
    /// The reset reason is `SysBrownOut` (`0x0F`).
    #[default]
    System,
}

/// Brownout detector configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, procmacros::BuilderLite)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub struct Config {
    /// The supply voltage below which the detector trips.
    threshold: Threshold,
    /// What the detector resets when it trips.
    reset_level: ResetLevel,
    /// Suspend flash access while the supply is below the threshold.
    flash_power_down: bool,
    /// Power down the RF circuits while the supply is below the threshold.
    rf_power_down: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            threshold: Threshold::default(),
            reset_level: ResetLevel::default(),
            flash_power_down: true,
            rf_power_down: true,
        }
    }
}

/// Brownout detector driver.
#[derive(Debug)]
pub struct Brownout<'d> {
    _lp_ana: LP_ANA<'d>,
}

impl<'d> Brownout<'d> {
    /// Takes the detector without changing its configuration.
    pub fn new(lp_ana: LP_ANA<'d>) -> Self {
        Self { _lp_ana: lp_ana }
    }

    /// Disarms the mode1 chip reset and arms the mode0 detector with its reset.
    pub fn apply_config(&mut self, config: &Config) {
        let regs = LP_ANA::regs();

        regs.fib_enable().modify(|r, w| {
            // SAFETY: only the mode1 bit changes, every other bit keeps its value.
            unsafe { w.bits(r.bits() & !FIB_BOD_MODE1) }
        });
        regs.bod_mode1_cntl()
            .modify(|_, w| w.bod_mode1_reset_ena().clear_bit());

        regs.bod_mode0_cntl().modify(|_, w| {
            // SAFETY: the value fits the 10-bit field.
            unsafe { w.bod_mode0_intr_wait().bits(INTR_WAIT_CYCLES) };
            w.bod_mode0_close_flash_ena().bit(config.flash_power_down);
            w.bod_mode0_pd_rf_ena().bit(config.rf_power_down)
        });

        regs.bod_mode0_cntl()
            .modify(|_, w| w.bod_mode0_cnt_clr().set_bit());
        regs.bod_mode0_cntl()
            .modify(|_, w| w.bod_mode0_cnt_clr().clear_bit());

        let system_reset = matches!(config.reset_level, ResetLevel::System);
        regs.bod_mode0_cntl().modify(|_, w| {
            // SAFETY: the value fits the 10-bit field.
            unsafe { w.bod_mode0_reset_wait().bits(RESET_WAIT_CYCLES) };
            w.bod_mode0_reset_ena().set_bit();
            w.bod_mode0_reset_sel().bit(system_reset)
        });

        // An unlocked read-modify-write on the analog I2C bus, keep it uninterruptible.
        crate::ESP_HAL_LOCK.lock(|| regi2c::I2C_BOD_THRESHOLD.write_field(config.threshold as u8));

        // Despite its name, this bit enables the mode0 detector itself.
        regs.bod_mode0_cntl()
            .modify(|_, w| w.bod_mode0_intr_ena().set_bit());
    }

    /// Returns the raw threshold level currently programmed into the detector.
    pub fn threshold_level(&self) -> u8 {
        regi2c::I2C_BOD_THRESHOLD.read()
    }
}
