#![no_std]
#![allow(incomplete_features)]
#![feature(generic_const_exprs)]
//! RMT-driven async 1-Wire driver for `esp-hal` 1.1.x.
//!
//! Ported from upstream v0.4.0 (<https://github.com/jonored/esp-hal-rmt-onewire>)
//! to the new `esp-hal::rmt` API:
//! - `RxChannelAsync` / `TxChannelAsync` traits are gone; `Channel<'_, Async, Tx/Rx>`
//!   carries inherent `transmit` / `receive` methods.
//! - `PulseCode` is now a newtype around `u32`, so buffers are `[PulseCode; N]`
//!   instead of `[u32; N]`, and `PulseCode::empty()` is spelled `end_marker()`.
//! - `configure_tx` / `configure_rx` take a config only; pins are attached
//!   separately via `Channel::with_pin`.
//! - The explicit `stop_tx` on the TX channel is no longer needed: dropping
//!   the `transmit` future runs `TxGuard::drop` which stops the channel.

use embassy_futures::select::*;
use esp_hal::Async;
use esp_hal::gpio::interconnect::InputSignal;
use esp_hal::gpio::{
    DriveMode, DriveStrength, Flex, InputConfig, Level, OutputConfig, Pin, Pull,
};
use esp_hal::rmt::{
    Channel, PulseCode, Rx, RxChannelConfig, RxChannelCreator, Tx, TxChannelConfig,
    TxChannelCreator,
};

use embedded_onewire::{OneWireAsync, OneWireError, OneWireResult, OneWireStatus};

pub struct OneWire<'a> {
    rx: Channel<'a, Async, Rx>,
    tx: Channel<'a, Async, Tx>,
    input: InputSignal<'a>,
}

impl<'a> OneWire<'a> {
    pub fn new<Txc, Rxc, P>(txcc: Txc, rxcc: Rxc, pin: P) -> Result<Self, Error>
    where
        Txc: TxChannelCreator<'a, Async>,
        Rxc: RxChannelCreator<'a, Async>,
        P: Pin + 'a,
    {
        let rx_config = RxChannelConfig::default()
            .with_clk_divider(80)
            .with_idle_threshold(1000)
            .with_filter_threshold(10)
            .with_carrier_modulation(false);
        let tx_config = TxChannelConfig::default()
            .with_clk_divider(80)
            .with_carrier_modulation(false);

        let mut pin: Flex = Flex::new(pin);

        pin.apply_input_config(&InputConfig::default().with_pull(Pull::Up));
        pin.apply_output_config(
            &OutputConfig::default()
                .with_drive_mode(DriveMode::OpenDrain)
                .with_drive_strength(DriveStrength::_40mA),
        );
        pin.set_input_enable(true);
        pin.set_output_enable(true);
        let (input, output) = pin.split();

        let tx = txcc
            .configure_tx(&tx_config)
            .map_err(Error::ConfigError)?
            .with_pin(output.with_output_inverter(true));
        let rx = rxcc
            .configure_rx(&rx_config)
            .map_err(Error::ConfigError)?
            .with_pin(input.clone().with_input_inverter(true));

        Ok(OneWire { rx, tx, input })
    }

    pub async fn reset(&mut self) -> Result<bool, Error> {
        let data = [
            PulseCode::new(Level::Low, 60, Level::High, 600),
            PulseCode::new(Level::Low, 600, Level::Low, 0),
            PulseCode::end_marker(),
        ];
        let mut indata = [PulseCode::default(); 10];

        self.send_and_receive(&mut indata, &data).await?;

        Ok(indata[0].length1() > 0
            && indata[0].length2() > 0
            && indata[1].length1() > 100
            && indata[1].length1() < 200)
    }

    pub async fn send_and_receive(
        &mut self,
        indata: &mut [PulseCode],
        data: &[PulseCode],
    ) -> Result<(), Error> {
        // Safety timeout pushed through the TX engine after the real
        // payload. If RX wins the race, the embracing select drops the TX
        // future and `TxGuard::drop` stops the channel for us — that's how
        // the timeout gets cancelled.
        //
        // Upstream used 30 ms; on ESP32 the RX `End` event was not firing
        // through `embassy_futures::select` within that window, so every
        // bus read ate the full 30 ms (search-all-ROMs took ~25 s for 6
        // devices). 2 ms is well above the longest legitimate operation:
        // the reset pulse is ~1.26 ms of TX + a ~60–240 µs slave presence
        // pulse, and exchange_bits transactions are ~150 µs. So 2 ms still
        // leaves plenty of margin for the RX engine to drain its captured
        // pulse codes via the 1 ms idle threshold.
        let delay = [PulseCode::new(Level::Low, 2000, Level::Low, 0)];
        if self.input.level() == Level::Low {
            return Err(Error::InputNotHigh);
        }

        // Split borrows so both halves of the select can mutate their own
        // channel without aliasing.
        let rx = &mut self.rx;
        let tx = &mut self.tx;

        // Polling order matters: select drives RX setup first, then TX, which
        // mirrors how the upstream crate relied on the RMT registers being
        // armed in that order.
        let res = select(rx.receive(indata), async {
            let r = tx.transmit(data).await;
            if r.is_ok() {
                let _ = tx.transmit(&delay).await;
            }
            r
        })
        .await;

        match res {
            Either::First(Ok(_)) => Ok(()),
            Either::First(Err(e)) => Err(Error::ReceiveError(e)),
            Either::Second(Ok(())) => Err(Error::ReceiveTimedOut),
            Either::Second(Err(e)) => Err(Error::SendError(e)),
        }
    }

    const ZERO_BIT_LEN: u16 = 70;
    const ONE_BIT_LEN: u16 = 3;

    pub fn encode_bit(bit: bool) -> PulseCode {
        if bit {
            PulseCode::new(
                Level::High,
                Self::ONE_BIT_LEN,
                Level::Low,
                Self::ZERO_BIT_LEN,
            )
        } else {
            PulseCode::new(
                Level::High,
                Self::ZERO_BIT_LEN,
                Level::Low,
                Self::ONE_BIT_LEN,
            )
        }
    }

    pub fn decode_bit(code: PulseCode) -> bool {
        code.length1() < 20
    }

    pub async fn exchange_byte(&mut self, byte: u8) -> Result<u8, Error> {
        let mut data = [PulseCode::default(); 10];
        let mut indata = [PulseCode::default(); 10];
        for n in 0..8 {
            data[n] = Self::encode_bit(0 != byte & (1 << n));
        }
        self.send_and_receive(&mut indata, &data).await?;
        let mut res: u8 = 0;
        for n in 0..8 {
            if Self::decode_bit(indata[n]) {
                res |= 1 << n;
            }
        }
        Ok(res)
    }

    pub async fn send_byte(&mut self, byte: u8) -> Result<(), Error> {
        let mut data = [PulseCode::default(); 10];
        for n in 0..8 {
            data[n] = Self::encode_bit(0 != byte & (1 << n));
        }
        self.tx.transmit(&data).await?;
        Ok(())
    }

    pub async fn exchange_bits<const N: usize>(
        &mut self,
        bits: [bool; N],
    ) -> Result<[bool; N], Error>
    where
        [(); N + 1]:,
    {
        let mut data = [PulseCode::default(); N + 1];
        let mut indata = [PulseCode::default(); N + 1];
        for n in 0..N {
            data[n] = Self::encode_bit(bits[n]);
        }
        self.send_and_receive(&mut indata, &data).await?;
        let mut res: [bool; N] = [false; N];
        for n in 0..N {
            res[n] = Self::decode_bit(indata[n]);
        }
        Ok(res)
    }

    pub async fn send_u64(&mut self, val: u64) -> Result<(), Error> {
        for byte in val.to_le_bytes() {
            self.send_byte(byte).await?;
        }
        Ok(())
    }

    pub async fn send_address(&mut self, val: Address) -> Result<(), Error> {
        self.send_u64(val.0).await
    }
}

/// Bus status returned by [`OneWireAsync::reset`].
///
/// The RMT master only observes the slave presence pulse; it has no way to
/// sense a bus short, so [`shortcircuit`](OneWireStatus::shortcircuit) is
/// always `false`. A bridge backend such as the DS2484 reports both.
#[derive(Debug, Clone, Copy)]
pub struct Status {
    presence: bool,
}

impl OneWireStatus for Status {
    fn presence(&self) -> bool {
        self.presence
    }

    fn shortcircuit(&self) -> bool {
        false
    }
}

/// Generic async 1-Wire master surface over the RMT bit-banger.
///
/// This is the seam that lets higher layers (the DS18B20 task, the search
/// driver in `embedded-onewire`) run unchanged against either this RMT bus
/// or an I2C bridge like the `ds2484` crate. Every method forwards to the
/// inherent RMT primitives above; the blanket `From<E> for OneWireError<E>`
/// in `embedded-onewire` lets `?` lift our [`Error`] into the trait's error.
impl OneWireAsync for OneWire<'_> {
    type Status = Status;
    type BusError = Error;

    async fn reset(&mut self) -> OneWireResult<Self::Status, Self::BusError> {
        // Disambiguate from this trait method: call the inherent `reset`.
        Ok(Status {
            presence: OneWire::reset(self).await?,
        })
    }

    async fn write_byte(&mut self, byte: u8) -> OneWireResult<(), Self::BusError> {
        self.send_byte(byte).await?;
        Ok(())
    }

    async fn read_byte(&mut self) -> OneWireResult<u8, Self::BusError> {
        // Reading a slot means writing all-ones and sampling what the slave
        // pulls low — exactly what `exchange_byte` does.
        Ok(self.exchange_byte(0xFF).await?)
    }

    async fn write_bit(&mut self, bit: bool) -> OneWireResult<(), Self::BusError> {
        self.exchange_bits([bit]).await?;
        Ok(())
    }

    async fn read_bit(&mut self) -> OneWireResult<bool, Self::BusError> {
        Ok(self.exchange_bits([true]).await?[0])
    }

    fn get_overdrive_mode(&mut self) -> bool {
        false
    }

    async fn set_overdrive_mode(&mut self, _enable: bool) -> OneWireResult<(), Self::BusError> {
        // The bit timings (`ZERO_BIT_LEN`/`ONE_BIT_LEN`) are fixed to
        // standard speed; overdrive isn't supported on this master.
        Err(OneWireError::Unimplemented)
    }
}

#[derive(Debug)]
pub enum Error {
    InputNotHigh,
    ReceiveTimedOut,
    ConfigError(esp_hal::rmt::ConfigError),
    ReceiveError(esp_hal::rmt::Error),
    SendError(esp_hal::rmt::Error),
}

impl From<esp_hal::rmt::Error> for Error {
    fn from(e: esp_hal::rmt::Error) -> Error {
        Error::SendError(e)
    }
}

#[derive(PartialEq, Eq, Clone, Copy)]
pub struct Address(pub u64);

impl core::fmt::Debug for Address {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        core::write!(f, "{:X?}", self.0.to_le_bytes())
    }
}

impl core::fmt::Display for Address {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> Result<(), core::fmt::Error> {
        for k in self.0.to_le_bytes() {
            core::write!(f, "{k:02X}")?;
        }
        Ok(())
    }
}

pub struct Search {
    command: u8,
    address: u64,
    #[cfg(feature = "search-masks")]
    address_mask: u64,
    last_discrepancy: Option<usize>,
    complete: bool,
}

#[derive(Debug)]
pub enum SearchError {
    SearchComplete,
    NoDevicesPresent,
    BusError(Error),
}

impl From<Error> for SearchError {
    fn from(e: Error) -> SearchError {
        SearchError::BusError(e)
    }
}

impl Default for Search {
    fn default() -> Self {
        Self::new()
    }
}

impl Search {
    pub fn new() -> Search {
        Search {
            command: 0xF0,
            address: 0,
            #[cfg(feature = "search-masks")]
            address_mask: 0,
            last_discrepancy: None,
            complete: false,
        }
    }
    pub fn new_alarm() -> Search {
        Search {
            command: 0xEC,
            address: 0,
            #[cfg(feature = "search-masks")]
            address_mask: 0,
            last_discrepancy: None,
            complete: false,
        }
    }
    pub async fn next(&mut self, ow: &mut OneWire<'_>) -> Result<Address, SearchError> {
        if self.complete {
            return Err(SearchError::SearchComplete);
        }
        let have_devices = ow.reset().await?;
        let mut last_zero = None;
        ow.send_byte(self.command).await?;
        if have_devices {
            for id_bit_number in 0..64 {
                let id_bits = ow.exchange_bits([true, true]).await?;
                let search_direction = match id_bits {
                    [false, true] => false,
                    [true, false] => true,
                    [true, true] => {
                        return Err(SearchError::NoDevicesPresent);
                    }
                    [false, false] => {
                        if self.last_discrepancy == Some(id_bit_number) {
                            true
                        } else if Some(id_bit_number) > self.last_discrepancy {
                            last_zero = Some(id_bit_number);
                            false
                        } else {
                            // Upstream PR #4: when following a previously-taken
                            // 0-path at a position before `last_discrepancy`, we
                            // still have to record it as a `last_zero` candidate
                            // so a later round can backtrack and walk the 1-path.
                            // Without this, searches over 3+ devices with certain
                            // ROM bit patterns terminate early and miss sensors.
                            let prev_bit = self.address & (1 << id_bit_number) != 0;
                            if !prev_bit {
                                last_zero = Some(id_bit_number);
                            }
                            prev_bit
                        }
                    }
                };
                if search_direction {
                    self.address |= 1 << id_bit_number;
                } else {
                    self.address &= !(1 << id_bit_number);
                }
                ow.exchange_bits([search_direction]).await?;
            }
            self.last_discrepancy = last_zero;
            self.complete = last_zero.is_none();
            Ok(Address(self.address))
        } else {
            Err(SearchError::NoDevicesPresent)
        }
    }
}
