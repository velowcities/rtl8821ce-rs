pub mod rx;
pub mod tx;

/// Compute available free descriptors in a circular ring (`wp` = write ptr, `rp` = read ptr).
/// One slot is always reserved to distinguish full from empty.
#[inline]
pub const fn avail_desc(wp: u32, rp: u32, len: u32) -> u32 {
    if len == 0 {
        return 0;
    }
    if rp > wp {
        rp - wp - 1
    } else {
        len - wp + rp - 1
    }
}
