//! SD card identification and capacity register types (`CSD`, `CID`, `CardType`, `CardInfo`).

use crate::protocol::BLOCK_SIZE;

/// Detected SD card generation and addressing mode.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum CardType {
    /// SD Version 1.x (byte-addressed).
    SdV1,
    /// SD Version 2.0+ Standard Capacity (SDSC, byte-addressed).
    SdV2StandardCapacity,
    /// SD Version 2.0+ High/Extended Capacity (SDHC/SDXC, 512-byte block-addressed).
    SdV2HighCapacity,
}

impl CardType {
    /// Returns `true` if read/write commands take a 512-byte block address (SDHC/SDXC).
    /// Returns `false` if they take a byte address (SDSC / SDv1).
    #[must_use]
    pub const fn is_block_addressed(self) -> bool {
        matches!(self, Self::SdV2HighCapacity)
    }
}

/// Extracts an inclusive bit range `[msb..=lsb]` from a 128-bit SD register using
/// SD specification bit numbering (bit 127 = MSB of `raw[0]`, bit 0 = LSB of `raw[15]`).
const fn extract_bits(raw: &[u8; 16], msb: u8, lsb: u8) -> u32 {
    debug_assert!(msb >= lsb && msb < 128 && (msb - lsb) < 32);
    let bits = u128::from_be_bytes(*raw);
    let width = msb - lsb + 1;
    ((bits >> lsb) & ((1u128 << width) - 1)) as u32
}

/// Parsed Card-Specific Data (`CSD`) register (16 bytes).
///
/// Supports CSD Structure Version 1.0 (SDSC), Version 2.0 (SDHC/SDXC), and Version 3.0 (SDUC).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Csd {
    raw: [u8; 16],
}

impl Csd {
    /// Parses a raw 16-byte CSD register.
    ///
    /// Returns `None` if `CSD_STRUCTURE` is not version 1.0 (`0`), 2.0 (`1`), or 3.0 (`2`),
    /// if CSDv1 `READ_BL_LEN` is outside the SD-spec range `9..=11`, or if the computed block
    /// count is zero.
    #[must_use]
    pub fn parse(raw: [u8; 16]) -> Option<Self> {
        let structure = extract_bits(&raw, 127, 126);
        let csd = Self { raw };
        match structure {
            0 => {
                // SD Physical Layer Spec Table 5-4: valid READ_BL_LEN values are 9, 10, 11.
                let read_bl_len = extract_bits(&raw, 83, 80);
                if !(9..=11).contains(&read_bl_len) || csd.num_blocks() == 0 {
                    return None;
                }
                Some(csd)
            }
            1 | 2 if csd.num_blocks() != 0 => Some(csd),
            _ => None,
        }
    }

    /// Returns the CSD structure version (`1`, `2`, or `3`).
    #[must_use]
    pub const fn csd_version(&self) -> u8 {
        extract_bits(&self.raw, 127, 126) as u8 + 1
    }

    /// Returns the total number of 512-byte blocks on the card.
    #[must_use]
    pub const fn num_blocks(&self) -> u64 {
        match extract_bits(&self.raw, 127, 126) {
            // CSD v1.0: capacity = (C_SIZE + 1) * 2^(C_SIZE_MULT + 2) * 2^(READ_BL_LEN) bytes
            0 => {
                let read_bl_len = extract_bits(&self.raw, 83, 80);
                let c_size = extract_bits(&self.raw, 73, 62) as u64;
                let c_size_mult = extract_bits(&self.raw, 49, 47);
                let shift = c_size_mult + 2 + read_bl_len;
                let bytes = (c_size + 1) << shift;
                bytes / (BLOCK_SIZE as u64)
            }
            // CSD v2.0 (SDHC/SDXC): C_SIZE is bits [69:48], capacity = (C_SIZE + 1) * 512 KiB
            1 => {
                let c_size = extract_bits(&self.raw, 69, 48) as u64;
                (c_size + 1) * 1024
            }
            // CSD v3.0 (SDUC): C_SIZE is bits [75:48], capacity = (C_SIZE + 1) * 512 KiB
            2 => {
                let c_size = extract_bits(&self.raw, 75, 48) as u64;
                (c_size + 1) * 1024
            }
            _ => 0,
        }
    }

    /// Returns the total card capacity in bytes.
    #[must_use]
    pub const fn size_bytes(&self) -> u64 {
        self.num_blocks() * (BLOCK_SIZE as u64)
    }

    /// Returns the raw 16-byte CSD register.
    #[must_use]
    pub const fn raw(&self) -> &[u8; 16] {
        &self.raw
    }
}

/// Parsed Card Identification (`CID`) register (16 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Cid {
    raw: [u8; 16],
}

impl Cid {
    /// Wraps a raw 16-byte CID register.
    #[must_use]
    pub const fn from_raw(raw: [u8; 16]) -> Self {
        Self { raw }
    }

    /// Manufacturer ID (`MID`).
    #[must_use]
    pub const fn manufacturer_id(&self) -> u8 {
        self.raw[0]
    }

    /// OEM / Application ID (`OID`, 2 ASCII bytes).
    #[must_use]
    pub const fn oem_id(&self) -> [u8; 2] {
        [self.raw[1], self.raw[2]]
    }

    /// Product name (`PNM`, 5 ASCII bytes).
    #[must_use]
    pub const fn product_name(&self) -> [u8; 5] {
        [
            self.raw[3],
            self.raw[4],
            self.raw[5],
            self.raw[6],
            self.raw[7],
        ]
    }

    /// Product revision (`PRV`) decoded as `(major, minor)`.
    #[must_use]
    pub const fn product_revision(&self) -> (u8, u8) {
        (self.raw[8] >> 4, self.raw[8] & 0x0F)
    }

    /// 32-bit product serial number (`PSN`).
    #[must_use]
    pub const fn serial_number(&self) -> u32 {
        u32::from_be_bytes([self.raw[9], self.raw[10], self.raw[11], self.raw[12]])
    }

    /// Manufacturing date (`MDT`) decoded as `(year, month)`.
    #[must_use]
    pub const fn manufacturing_date(&self) -> (u16, u8) {
        let mdt = extract_bits(&self.raw, 19, 8);
        let year = 2000 + ((mdt >> 4) as u16);
        let month = (mdt & 0x0F) as u8;
        (year, month)
    }

    /// Returns the raw 16-byte CID register.
    #[must_use]
    pub const fn raw(&self) -> &[u8; 16] {
        &self.raw
    }
}

/// Summary of an initialized SD card's identity, type, and capacity.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CardInfo {
    /// Detected card type and addressing mode.
    pub card_type: CardType,
    /// Card-Specific Data (`CSD`) register.
    pub csd: Csd,
    /// Card Identification (`CID`) register.
    pub cid: Cid,
}

impl CardInfo {
    /// Total number of 512-byte blocks on the card.
    #[must_use]
    pub const fn num_blocks(&self) -> u64 {
        self.csd.num_blocks()
    }

    /// Total capacity of the card in bytes.
    #[must_use]
    pub const fn size_bytes(&self) -> u64 {
        self.csd.size_bytes()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn set_bits(raw: &mut [u8; 16], msb: u8, lsb: u8, value: u32) {
        for bit in lsb..=msb {
            let shift = bit - lsb;
            let bit_val = ((value >> shift) & 1) as u8;
            let byte_idx = (127 - bit) as usize / 8;
            let bit_in_byte = bit % 8;
            raw[byte_idx] &= !(1 << bit_in_byte);
            raw[byte_idx] |= bit_val << bit_in_byte;
        }
    }

    #[test]
    fn parse_csd_v1() {
        // Construct a 1 GiB SDSC card:
        // READ_BL_LEN = 9 (512 B), C_SIZE_MULT = 7 (mult = 512), C_SIZE = 4095 (4096 * 512 * 512 = 1 GiB)
        let mut raw = [0u8; 16];
        set_bits(&mut raw, 127, 126, 0);
        set_bits(&mut raw, 83, 80, 9);
        set_bits(&mut raw, 73, 62, 4095);
        set_bits(&mut raw, 49, 47, 7);

        let csd = Csd::parse(raw).expect("valid CSDv1");
        assert_eq!(csd.csd_version(), 1);
        assert_eq!(csd.size_bytes(), 1024 * 1024 * 1024);
        assert_eq!(csd.num_blocks(), 2 * 1024 * 1024);
        assert_eq!(csd.raw(), &raw);
    }

    #[test]
    fn parse_csd_v1_rejects_invalid_read_bl_len() {
        for bad_len in [0u32, 8, 12, 15] {
            let mut raw = [0u8; 16];
            set_bits(&mut raw, 127, 126, 0);
            set_bits(&mut raw, 83, 80, bad_len);
            set_bits(&mut raw, 73, 62, 100);
            set_bits(&mut raw, 49, 47, 2);
            assert_eq!(Csd::parse(raw), None, "expected None for READ_BL_LEN={bad_len}");
        }
    }

    #[test]
    fn parse_csd_v2() {
        // Construct a 32 GiB SDHC card: C_SIZE = 65535 -> 65536 * 512 KiB = 32 GiB
        let mut raw = [0u8; 16];
        set_bits(&mut raw, 127, 126, 1);
        set_bits(&mut raw, 69, 48, 65535);

        let csd = Csd::parse(raw).expect("valid CSDv2");
        assert_eq!(csd.csd_version(), 2);
        assert_eq!(csd.size_bytes(), 32 * 1024 * 1024 * 1024);
        assert_eq!(csd.num_blocks(), 65536 * 1024);
    }

    #[test]
    fn parse_csd_v3() {
        // Construct a 4 TiB SDUC card: C_SIZE = (4 TiB / 512 KiB) - 1 = 8_388_607
        let mut raw = [0u8; 16];
        set_bits(&mut raw, 127, 126, 2);
        set_bits(&mut raw, 75, 48, 8_388_607);

        let csd = Csd::parse(raw).expect("valid CSDv3");
        assert_eq!(csd.csd_version(), 3);
        assert_eq!(csd.size_bytes(), 4u64 * 1024 * 1024 * 1024 * 1024);
    }

    #[test]
    fn parse_csd_rejects_reserved_version() {
        let mut raw = [0u8; 16];
        set_bits(&mut raw, 127, 126, 3);
        assert_eq!(Csd::parse(raw), None);
    }

    #[test]
    fn parse_cid_fields() {
        let mut raw = [
            0x03, // MID
            b'S', b'D', // OID
            b'S', b'U', b'3', b'2', b'G', // PNM
            0x85, // PRV = 8.5
            0x12, 0x34, 0x56, 0x78, // PSN
            0x00, 0x00, // MDT placeholder
            0x01, // CRC + end bit
        ];
        // MDT: year = 2025 (0x19), month = 11 (0xB)
        set_bits(&mut raw, 19, 8, (25 << 4) | 11);

        let cid = Cid::from_raw(raw);
        assert_eq!(cid.manufacturer_id(), 0x03);
        assert_eq!(cid.oem_id(), *b"SD");
        assert_eq!(cid.product_name(), *b"SU32G");
        assert_eq!(cid.product_revision(), (8, 5));
        assert_eq!(cid.serial_number(), 0x1234_5678);
        assert_eq!(cid.manufacturing_date(), (2025, 11));
        assert_eq!(cid.raw(), &raw);
    }
}
