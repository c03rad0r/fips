//! Fragmentation, reassembly, ACK/NACK retransmission and deduplication.
//!
//! The link is deliberately sans-IO: callers submit frames, feed received
//! radio packets, and poll for retransmits. That makes every path testable
//! without a radio or a serial port.

use std::collections::{BTreeMap, HashMap};

use thiserror::Error;

use crate::config::LinkConfig;
use crate::frame::{
    CRC_SIZE, Frame, FrameError, FrameKind, HEADER_SIZE, MAX_FRAGMENTS, ack_payload, bitmap_get,
    bitmap_len, bitmap_set, parse_ack_payload,
};

pub const BROADCAST_ID: u32 = 0xFFFF_FFFF;

#[derive(Debug, Error)]
pub enum LinkError {
    #[error("frame too large: {size} > mtu {mtu}")]
    FrameTooLarge { size: usize, mtu: usize },
    #[error("too many fragments: {0}")]
    TooManyFragments(usize),
    #[error("pending queue is full")]
    QueueFull,
    #[error(transparent)]
    Frame(#[from] FrameError),
    #[error("invalid link configuration: {0}")]
    Config(String),
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LinkStats {
    pub frames_tx: u64,
    pub frames_rx: u64,
    pub fragments_tx: u64,
    pub fragments_rx: u64,
    pub retransmits: u64,
    pub dropped_tx: u64,
    pub dropped_rx: u64,
    pub duplicates: u64,
    pub crc_errors: u64,
    pub acks_tx: u64,
    pub acks_rx: u64,
    pub acks_matched: u64,
    pub acks_no_pending: u64,
    pub acks_wrong_frag: u64,
    pub acks_bad: u64,
}

#[derive(Debug, Default, Clone)]
pub struct RxOutcome {
    /// Complete FIPS frames, with the source link id.
    pub delivered: Vec<(u32, Vec<u8>)>,
    /// Encoded packets that must be written to the bridge.
    pub outbound: Vec<Vec<u8>>,
}

struct Pending {
    encoded: Vec<Vec<u8>>,
    acked: Vec<bool>,
    sent_at: u64,
    retries: u8,
}

struct Reassembly {
    frag_count: u8,
    bitmap: Vec<u8>,
    data: Vec<u8>,
    lens: Vec<usize>,
    last_update: u64,
}

/// An ACK that is held briefly so a multi-fragment burst can finish before the
/// half-duplex radio turns around.
struct PendingAck {
    src: u32,
    epoch: u16,
    seq: u16,
    frag_count: u8,
    bitmap: Vec<u8>,
    due_ms: u64,
}

pub struct Link {
    cfg: LinkConfig,
    epoch: u16,
    next_seq: u16,
    pending: BTreeMap<u16, Pending>,
    reassembly: HashMap<(u32, u16, u16), Reassembly>,
    pending_acks: HashMap<(u32, u16, u16), PendingAck>,
    completed: HashMap<(u32, u16, u16), u64>,
    stats: LinkStats,
}

impl Link {
    pub fn new(cfg: LinkConfig) -> Result<Self, LinkError> {
        if cfg.max_fragment_payload() < 32 {
            return Err(LinkError::Config(
                "radio_payload too small for link header".to_string(),
            ));
        }
        if cfg.mtu < 64 {
            return Err(LinkError::Config("mtu must be at least 64".to_string()));
        }
        let epoch = (std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_millis() as u16)
            .unwrap_or(1))
        .max(1);
        Ok(Self {
            cfg,
            epoch,
            next_seq: 1,
            pending: BTreeMap::new(),
            reassembly: HashMap::new(),
            pending_acks: HashMap::new(),
            completed: HashMap::new(),
            stats: LinkStats::default(),
        })
    }

    pub fn local_id(&self) -> u32 {
        self.cfg.local_id
    }

    pub fn epoch(&self) -> u16 {
        self.epoch
    }

    pub fn mtu(&self) -> u16 {
        self.cfg.mtu
    }

    pub fn stats(&self) -> &LinkStats {
        &self.stats
    }

    pub fn pending_len(&self) -> usize {
        self.pending.len()
    }

    pub fn is_master(&self) -> bool {
        self.cfg.is_master
    }

    /// Encode a link-layer poll. The master sends one when it has no data so
    /// the slave can transmit its own queued frames.
    pub fn poll_frame(&self) -> Result<Vec<u8>, LinkError> {
        let frame = Frame {
            kind: FrameKind::Poll,
            flags: 0,
            src: self.cfg.local_id,
            dst: BROADCAST_ID,
            epoch: self.epoch,
            seq: 0,
            frag_idx: 0,
            frag_count: 0,
            payload: &[],
        };
        let mut buf = Vec::with_capacity(HEADER_SIZE + CRC_SIZE);
        frame.encode(&mut buf)?;
        Ok(buf)
    }

    pub fn reassembly_len(&self) -> usize {
        self.reassembly.len()
    }

    /// Fragment and encode a FIPS frame. The returned packets should be sent
    /// immediately; `poll` later returns retransmits.
    pub fn submit(&mut self, data: &[u8], dst: u32, now: u64) -> Result<Vec<Vec<u8>>, LinkError> {
        if data.len() > self.cfg.mtu as usize {
            return Err(LinkError::FrameTooLarge {
                size: data.len(),
                mtu: self.cfg.mtu as usize,
            });
        }
        if self.pending.len() >= 64 {
            return Err(LinkError::QueueFull);
        }
        let max_payload = self.cfg.max_fragment_payload();
        let frag_count = if data.is_empty() {
            1
        } else {
            data.len().div_ceil(max_payload)
        };
        if frag_count > MAX_FRAGMENTS as usize {
            return Err(LinkError::TooManyFragments(frag_count));
        }

        let mut seq = self.next_seq;
        while self.pending.contains_key(&seq) {
            seq = seq.wrapping_add(1);
        }
        self.next_seq = seq.wrapping_add(1);

        let mut encoded = Vec::with_capacity(frag_count);
        for idx in 0..frag_count {
            let start = idx * max_payload;
            let end = (start + max_payload).min(data.len());
            let payload = if start <= end { &data[start..end] } else { &[] };
            let frame = Frame::data(
                self.cfg.local_id,
                dst,
                self.epoch,
                seq,
                idx as u8,
                frag_count as u8,
                payload,
            );
            let mut buf = Vec::with_capacity(HEADER_SIZE + payload.len() + CRC_SIZE);
            frame.encode(&mut buf)?;
            encoded.push(buf);
        }

        self.stats.frames_tx += 1;
        self.stats.fragments_tx += frag_count as u64;
        self.pending.insert(
            seq,
            Pending {
                acked: vec![false; frag_count],
                encoded: encoded.clone(),
                sent_at: now,
                retries: 0,
            },
        );
        Ok(encoded)
    }

    /// Process one received radio packet.
    pub fn process(&mut self, packet: &[u8], now: u64) -> Result<RxOutcome, LinkError> {
        let frame = match Frame::decode(packet) {
            Ok(frame) => frame,
            Err(err) => {
                if matches!(err, FrameError::BadCrc) {
                    self.stats.crc_errors += 1;
                }
                return Err(LinkError::Frame(err));
            }
        };

        if frame.src == self.cfg.local_id {
            return Ok(RxOutcome::default());
        }
        if frame.dst != self.cfg.local_id && frame.dst != BROADCAST_ID {
            return Ok(RxOutcome::default());
        }

        match frame.kind {
            FrameKind::Data => self.process_data(&frame, now),
            FrameKind::Ack | FrameKind::Nack => self.process_ack(&frame, now),
            FrameKind::Beacon | FrameKind::Poll => Ok(RxOutcome::default()),
        }
    }

    fn process_data(&mut self, frame: &Frame<'_>, now: u64) -> Result<RxOutcome, LinkError> {
        let frag_count = frame.frag_count;
        if frag_count == 0 || frame.frag_idx >= frag_count {
            self.stats.dropped_rx += 1;
            return Ok(RxOutcome::default());
        }
        let max_payload = self.cfg.max_fragment_payload();
        let max_frags = self.cfg.mtu.div_ceil(max_payload as u16) + 1;
        if frag_count as u16 > max_frags {
            self.stats.dropped_rx += 1;
            return Ok(RxOutcome::default());
        }
        if frame.payload.len() > max_payload {
            self.stats.dropped_rx += 1;
            return Ok(RxOutcome::default());
        }

        let key = (frame.src, frame.epoch, frame.seq);
        if self.completed.contains_key(&key) {
            self.stats.duplicates += 1;
            return self.queue_ack(
                frame,
                frag_count,
                &vec![0xFF; bitmap_len(frag_count)],
                true,
                now,
            );
        }

        let entry = self.reassembly.entry(key).or_insert_with(|| Reassembly {
            frag_count,
            bitmap: vec![0u8; bitmap_len(frag_count)],
            data: vec![0u8; frag_count as usize * max_payload],
            lens: vec![0usize; frag_count as usize],
            last_update: now,
        });
        if entry.frag_count != frag_count {
            self.stats.dropped_rx += 1;
            self.reassembly.remove(&key);
            return Ok(RxOutcome::default());
        }
        let start = frame.frag_idx as usize * max_payload;
        let end = start + frame.payload.len();
        if end > entry.data.len() {
            self.stats.dropped_rx += 1;
            self.reassembly.remove(&key);
            return Ok(RxOutcome::default());
        }
        entry.data[start..end].copy_from_slice(frame.payload);
        entry.lens[frame.frag_idx as usize] = frame.payload.len();
        bitmap_set(&mut entry.bitmap, frame.frag_idx);
        entry.last_update = now;
        self.stats.fragments_rx += 1;

        let complete = (0..frag_count).all(|idx| bitmap_get(&entry.bitmap, idx));
        if !complete {
            let bitmap = entry.bitmap.clone();
            return self.queue_ack(frame, frag_count, &bitmap, false, now);
        }

        let last_len = entry.lens[(frag_count - 1) as usize];
        let total_len = (frag_count as usize - 1) * max_payload + last_len;
        let data = entry.data[..total_len].to_vec();
        let bitmap = entry.bitmap.clone();
        self.reassembly.remove(&key);
        self.completed.insert(key, now);
        self.stats.frames_rx += 1;

        let mut outcome = self.queue_ack(frame, frag_count, &bitmap, true, now)?;
        outcome.delivered.push((frame.src, data));
        Ok(outcome)
    }

    fn process_ack(&mut self, frame: &Frame<'_>, now: u64) -> Result<RxOutcome, LinkError> {
        let Some((frag_count, bitmap)) = parse_ack_payload(frame.payload) else {
            self.stats.acks_rx += 1;
            self.stats.acks_bad += 1;
            return Ok(RxOutcome::default());
        };
        self.stats.acks_rx += 1;

        let Some(pending) = self.pending.get_mut(&frame.seq) else {
            self.stats.acks_no_pending += 1;
            return Ok(RxOutcome::default());
        };
        if frag_count as usize != pending.encoded.len() {
            self.stats.acks_wrong_frag += 1;
            return Ok(RxOutcome::default());
        }
        self.stats.acks_matched += 1;
        for idx in 0..frag_count {
            if bitmap_get(bitmap, idx) {
                if let Some(slot) = pending.acked.get_mut(idx as usize) {
                    *slot = true;
                }
            }
        }
        if pending.acked.iter().all(|&acked| acked) {
            self.pending.remove(&frame.seq);
            return Ok(RxOutcome::default());
        }

        // Some fragments are still missing. Retransmit them now; the sender's
        // timer is a backstop for a lost ACK.
        let mut outbound = Vec::new();
        for (idx, packet) in pending.encoded.iter().enumerate() {
            if !pending.acked[idx] {
                outbound.push(packet.clone());
            }
        }
        pending.sent_at = now;
        self.stats.retransmits += outbound.len() as u64;
        Ok(RxOutcome {
            delivered: Vec::new(),
            outbound,
        })
    }

    /// Immediate ACK when `ack_delay_ms` is zero, otherwise hold the ACK until
    /// the burst has had time to arrive. `poll()` emits it.
    fn queue_ack(
        &mut self,
        frame: &Frame<'_>,
        frag_count: u8,
        bitmap: &[u8],
        complete: bool,
        now: u64,
    ) -> Result<RxOutcome, LinkError> {
        // A complete message is safe to ACK at once: the sender has finished
        // its fragment burst. Only a partial message needs the delay.
        if complete || self.cfg.ack_delay_ms == 0 {
            return self.ack_outcome(frame, frag_count, bitmap, false);
        }
        let key = (frame.src, frame.epoch, frame.seq);
        if self.pending_acks.len() >= 256 && !self.pending_acks.contains_key(&key) {
            // Bound the map if the peer never acknowledges; the oldest entry is
            // the least useful and will be retransmitted anyway.
            if let Some(oldest) = self
                .pending_acks
                .iter()
                .min_by_key(|(_, ack)| ack.due_ms)
                .map(|(key, _)| *key)
            {
                self.pending_acks.remove(&oldest);
            }
        }
        self.pending_acks.insert(
            key,
            PendingAck {
                src: frame.src,
                epoch: frame.epoch,
                seq: frame.seq,
                frag_count,
                bitmap: bitmap.to_vec(),
                due_ms: now + self.cfg.ack_delay_ms,
            },
        );
        Ok(RxOutcome::default())
    }

    fn encode_ack(
        &mut self,
        dst: u32,
        epoch: u16,
        seq: u16,
        frag_count: u8,
        bitmap: &[u8],
        nack: bool,
    ) -> Result<Vec<u8>, LinkError> {
        let payload = ack_payload(frag_count, bitmap);
        let ack = Frame {
            kind: if nack {
                FrameKind::Nack
            } else {
                FrameKind::Ack
            },
            flags: 0,
            src: self.cfg.local_id,
            dst,
            epoch,
            seq,
            frag_idx: 0,
            frag_count: 0,
            payload: &payload,
        };
        let mut buf = Vec::with_capacity(HEADER_SIZE + payload.len() + CRC_SIZE);
        ack.encode(&mut buf)?;
        self.stats.acks_tx += 1;
        Ok(buf)
    }

    fn ack_outcome(
        &mut self,
        frame: &Frame<'_>,
        frag_count: u8,
        bitmap: &[u8],
        nack: bool,
    ) -> Result<RxOutcome, LinkError> {
        let buf = self.encode_ack(frame.src, frame.epoch, frame.seq, frag_count, bitmap, nack)?;
        Ok(RxOutcome {
            delivered: Vec::new(),
            outbound: vec![buf],
        })
    }

    /// Return retransmits and expire stale reassemblies / dedup entries.
    pub fn poll(&mut self, now: u64) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        let mut drop_seqs = Vec::new();
        for (&seq, pending) in self.pending.iter_mut() {
            if now.saturating_sub(pending.sent_at) < self.cfg.ack_timeout_ms {
                continue;
            }
            if pending.retries >= self.cfg.max_retries {
                drop_seqs.push(seq);
                continue;
            }
            pending.retries += 1;
            pending.sent_at = now;
            for (idx, packet) in pending.encoded.iter().enumerate() {
                if !pending.acked[idx] {
                    out.push(packet.clone());
                }
            }
        }
        for seq in drop_seqs {
            if let Some(pending) = self.pending.remove(&seq) {
                self.stats.dropped_tx += pending.encoded.len() as u64;
            }
        }
        self.stats.retransmits += out.len() as u64;

        let stale: Vec<_> = self
            .reassembly
            .iter()
            .filter(|(_, entry)| {
                now.saturating_sub(entry.last_update) > self.cfg.reassembly_timeout_ms
            })
            .map(|(key, _)| *key)
            .collect();
        for key in stale {
            self.reassembly.remove(&key);
            self.pending_acks.remove(&key);
            self.stats.dropped_rx += 1;
        }

        let due: Vec<_> = self
            .pending_acks
            .iter()
            .filter(|(_, ack)| now >= ack.due_ms)
            .map(|(key, _)| *key)
            .collect();
        for key in due {
            let Some(ack) = self.pending_acks.remove(&key) else {
                continue;
            };
            if let Ok(buf) = self.encode_ack(ack.src, ack.epoch, ack.seq, ack.frag_count, &ack.bitmap, false) {
                out.push(buf);
            }
        }

        self.completed
            .retain(|_, at| now.saturating_sub(*at) <= self.cfg.dedup_window_ms);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(id: u32) -> LinkConfig {
        LinkConfig {
            local_id: id,
            ..LinkConfig::default()
        }
    }

    fn pair() -> (Link, Link) {
        let mut a = Link::new(cfg(1)).unwrap();
        let mut b = Link::new(cfg(2)).unwrap();
        // Give the two ends different epochs so keys cannot collide in a test.
        a.epoch = 10;
        b.epoch = 20;
        (a, b)
    }

    #[test]
    fn partial_message_ack_is_delayed_and_complete_ack_is_immediate() {
        let mut a = Link::new(LinkConfig {
            local_id: 1,
            ack_delay_ms: 10,
            ..LinkConfig::default()
        })
        .unwrap();
        let mut b = Link::new(LinkConfig {
            local_id: 2,
            ack_delay_ms: 10,
            ..LinkConfig::default()
        })
        .unwrap();
        a.epoch = 10;
        b.epoch = 20;

        let data = vec![0x33; 400];
        let packets = a.submit(&data, 2, 0).unwrap();
        assert_eq!(packets.len(), 2, "400 bytes is two fragments");

        // First fragment only: the bitmap ACK waits, so the sender's burst has
        // time to arrive.
        let first = b.process(&packets[0], 100).unwrap();
        assert!(first.outbound.is_empty());
        assert!(first.delivered.is_empty());
        assert!(b.poll(109).is_empty(), "partial ACK is not due yet");
        let partial = b.poll(110);
        assert_eq!(partial.len(), 1, "partial bitmap ACK after the delay");

        // The final fragment completes the message and is ACKed immediately.
        let second = b.process(&packets[1], 111).unwrap();
        assert_eq!(second.outbound.len(), 1, "complete ACK is immediate");
        assert_eq!(second.delivered.len(), 1);
        assert_eq!(second.delivered[0].1, data);

        a.process(&second.outbound[0], 112).unwrap();
        assert_eq!(a.pending_len(), 0);
    }

    #[test]
    fn roundtrip_one_frame() {
        let (mut a, mut b) = pair();
        let data = vec![0x5A; 500];
        let packets = a.submit(&data, 2, 0).unwrap();
        let mut delivered = Vec::new();
        let mut acks = Vec::new();
        for packet in &packets {
            let mut outcome = b.process(packet, 1).unwrap();
            delivered.append(&mut outcome.delivered);
            acks.append(&mut outcome.outbound);
        }
        assert_eq!(delivered.len(), 1);
        assert_eq!(delivered[0].1, data);
        assert_eq!(b.stats().frames_rx, 1);
        assert!(!acks.is_empty());
        for packet in &acks {
            a.process(packet, 2).unwrap();
        }
        assert_eq!(a.pending_len(), 0);
    }

    #[test]
    fn delivers_large_frame() {
        let (mut a, mut b) = pair();
        let data: Vec<u8> = (0..1400).map(|i| (i % 251) as u8).collect();
        let packets = a.submit(&data, 2, 0).unwrap();
        let mut delivered = Vec::new();
        for packet in &packets {
            delivered.extend(b.process(packet, 1).unwrap().delivered);
        }
        assert_eq!(delivered.len(), 1);
        assert_eq!(delivered[0].0, 1);
        assert_eq!(delivered[0].1, data);
    }

    #[test]
    fn retransmits_missing_fragment() {
        let (mut a, mut b) = pair();
        let data = vec![0x77; 700];
        let packets = a.submit(&data, 2, 0).unwrap();
        assert!(packets.len() >= 3);

        // Drop the second fragment.
        let mut delivered = Vec::new();
        for (idx, packet) in packets.iter().enumerate() {
            if idx == 1 {
                continue;
            }
            delivered.extend(b.process(packet, 1).unwrap().delivered);
        }
        assert!(delivered.is_empty());

        let retransmit = a.poll(41);
        assert!(!retransmit.is_empty());
        for packet in &retransmit {
            delivered.extend(b.process(packet, 42).unwrap().delivered);
        }
        assert_eq!(delivered.len(), 1);
        assert_eq!(delivered[0].1, data);
    }

    #[test]
    fn ignores_duplicate_frame() {
        let (mut a, mut b) = pair();
        let data = b"duplicate me".to_vec();
        let packets = a.submit(&data, 2, 0).unwrap();
        let mut delivered = Vec::new();
        for packet in &packets {
            delivered.extend(b.process(packet, 1).unwrap().delivered);
        }
        for packet in &packets {
            delivered.extend(b.process(packet, 2).unwrap().delivered);
        }
        assert_eq!(delivered.len(), 1);
        assert_eq!(b.stats().duplicates, packets.len() as u64);
    }

    #[test]
    fn rejects_oversized_frame() {
        let mut a = Link::new(cfg(1)).unwrap();
        let data = vec![0u8; 2000];
        assert!(matches!(
            a.submit(&data, 2, 0),
            Err(LinkError::FrameTooLarge { .. })
        ));
    }

    #[test]
    fn expires_incomplete_reassembly() {
        let (mut a, mut b) = pair();
        let data = vec![0u8; 700];
        let packets = a.submit(&data, 2, 0).unwrap();
        for packet in packets.iter().skip(1) {
            b.process(packet, 1).unwrap();
        }
        assert_eq!(b.reassembly_len(), 1);
        b.poll(1000);
        assert_eq!(b.reassembly_len(), 0);
        assert_eq!(b.stats().dropped_rx, 1);
    }

    #[test]
    fn out_of_order_fragments_reassemble() {
        let (mut a, mut b) = pair();
        let data = vec![0x42; 900];
        let packets = a.submit(&data, 2, 0).unwrap();
        let mut delivered = Vec::new();
        for packet in packets.iter().rev() {
            delivered.extend(b.process(packet, 1).unwrap().delivered);
        }
        assert_eq!(delivered.len(), 1);
        assert_eq!(delivered[0].1, data);
    }

    #[test]
    fn bad_crc_is_counted() {
        let (mut a, mut b) = pair();
        let packets = a.submit(b"hello", 2, 0).unwrap();
        let mut packet = packets[0].clone();
        let last = packet.len() - 1;
        packet[last] ^= 0xFF;
        assert!(b.process(&packet, 1).is_err());
        assert_eq!(b.stats().crc_errors, 1);
    }
}
