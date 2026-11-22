//! LR2021/FLRC transport for FIPS.
//!
//! The host owns the link layer (fragmentation, reassembly, ACK/NACK and
//! deduplication); the RP2040 bridge is a raw packet pipe. See
//! `crates/fips-lr2021` for the protocol and tests.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{SystemTime, UNIX_EPOCH};

use crossbeam_channel::{RecvTimeoutError, Sender, bounded, unbounded};

use crate::config::Lr2021Config;
use crate::transport::{
    DiscoveredPeer, PacketTx, ReceivedPacket, Transport, TransportAddr, TransportError,
    TransportId, TransportState, TransportType,
};
use fips_lr2021::bridge::{BridgeKind, RxPayload};
use fips_lr2021::{Link, send_packets};

/// Native FIPS transport over an LR2021 USB bridge.
pub struct Lr2021Transport {
    transport_id: TransportId,
    name: Option<String>,
    config: Lr2021Config,
    state: TransportState,
    packet_tx: PacketTx,
    mtu: u16,
    link: Arc<Mutex<Option<Link>>>,
    tx_packets: Sender<Vec<Vec<u8>>>,
    /// FIPS frames waiting to be submitted. The submitter keeps at most one
    /// link message in flight so a half-duplex radio never has data and an ACK
    /// crossing on the air at the same time.
    submit_tx: Sender<(u32, Vec<u8>)>,
    tx_pacing_ms: u64,
    stop: Arc<AtomicBool>,
    threads: Vec<JoinHandle<()>>,
}

impl Lr2021Transport {
    pub fn new(
        transport_id: TransportId,
        name: Option<String>,
        config: Lr2021Config,
        packet_tx: PacketTx,
    ) -> Self {
        let mtu = config.mtu.unwrap_or(1400);
        let tx_pacing_ms = config.tx_pacing_ms.unwrap_or(0);
        let (tx_packets, _rx_packets) = unbounded();
        let (submit_tx, _submit_rx) = bounded(128);
        Self {
            transport_id,
            name,
            config,
            state: TransportState::Configured,
            packet_tx,
            mtu,
            link: Arc::new(Mutex::new(None)),
            tx_packets,
            submit_tx,
            tx_pacing_ms,
            stop: Arc::new(AtomicBool::new(false)),
            threads: Vec::new(),
        }
    }

    pub fn name(&self) -> Option<&str> {
        self.name.as_deref()
    }

    pub fn set_state(&mut self, state: TransportState) {
        self.state = state;
    }

    fn start_inner(&mut self) -> Result<(), TransportError> {
        let bridge_cfg = self
            .config
            .bridge_config()
            .map_err(TransportError::StartFailed)?;
        let link_cfg = self
            .config
            .link_config()
            .map_err(TransportError::StartFailed)?;

        let is_master = link_cfg.is_master;
        let (reader, link) = fips_lr2021::open_device(&bridge_cfg, link_cfg)
            .map_err(|e| TransportError::StartFailed(e.to_string()))?;
        let mut writer = reader
            .try_clone()
            .map_err(|e| TransportError::StartFailed(format!("serial clone: {e}")))?;

        *self.link.lock().unwrap() = Some(link);
        let link = Arc::clone(&self.link);
        let stop = Arc::clone(&self.stop);
        let packet_tx = self.packet_tx.clone();
        let transport_id = self.transport_id;
        let (tx_packets, rx_packets) = unbounded::<Vec<Vec<u8>>>();
        self.tx_packets = tx_packets.clone();
        let (ack_packets, ack_rx) = unbounded::<Vec<u8>>();
        let (submit_tx, submit_rx) = bounded::<(u32, Vec<u8>)>(128);
        self.submit_tx = submit_tx;
        let opportunity = Arc::new(AtomicBool::new(false));

        // Writer: ACKs have priority over queued data, and every frame is
        // paced so the bridge's small radio queue cannot overflow.
        let writer_stop = Arc::clone(&stop);
        let pacing_ms = self.tx_pacing_ms;
        self.threads.push(thread::spawn(move || {
            while !writer_stop.load(Ordering::Relaxed) {
                while let Ok(ack) = ack_rx.try_recv() {
                    if let Err(e) = writer.write_frame(BridgeKind::Tx, &ack) {
                        tracing::warn!(error = %e, "lr2021 serial write failed");
                    }
                    if pacing_ms > 0 {
                        thread::sleep(std::time::Duration::from_millis(pacing_ms));
                    }
                }
                let batch = match rx_packets.recv_timeout(std::time::Duration::from_millis(10))
                {
                    Ok(batch) => Some(batch),
                    Err(RecvTimeoutError::Timeout) => None,
                    Err(RecvTimeoutError::Disconnected) => break,
                };
                if let Some(packets) = batch {
                    for packet in &packets {
                        // An ACK that arrived mid-batch goes out first.
                        while let Ok(ack) = ack_rx.try_recv() {
                            if let Err(e) = writer.write_frame(BridgeKind::Tx, &ack) {
                                tracing::warn!(error = %e, "lr2021 serial write failed");
                            }
                            if pacing_ms > 0 {
                                thread::sleep(std::time::Duration::from_millis(pacing_ms));
                            }
                        }
                        if let Err(e) = writer.write_frame(BridgeKind::Tx, packet) {
                            tracing::warn!(error = %e, "lr2021 serial write failed");
                            break;
                        }
                        if pacing_ms > 0 {
                            thread::sleep(std::time::Duration::from_millis(pacing_ms));
                        }
                    }
                }
            }
        }));

        // Submitter: one link message in flight, and on a half-duplex link only
        // the master initiates. A slave waits for a frame from the master; a
        // master polls when it has nothing else to send.
        let submitter_link = Arc::clone(&link);
        let submitter_stop = Arc::clone(&stop);
        let submitter_tx = tx_packets.clone();
        let submitter_opportunity = Arc::clone(&opportunity);
        self.threads.push(thread::spawn(move || {
            let mut last_poll = std::time::Instant::now();
            while !submitter_stop.load(Ordering::Relaxed) {
                let (dst, data) =
                    match submit_rx.recv_timeout(std::time::Duration::from_millis(10)) {
                        Ok(item) => item,
                        Err(RecvTimeoutError::Timeout) => {
                            if is_master
                                && last_poll.elapsed()
                                    >= std::time::Duration::from_millis(20)
                            {
                                let poll = {
                                    let guard = submitter_link.lock().unwrap();
                                    guard.as_ref().and_then(|link| {
                                        if link.pending_len() == 0 {
                                            link.poll_frame().ok()
                                        } else {
                                            None
                                        }
                                    })
                                };
                                if let Some(poll) = poll {
                                    let _ = submitter_tx.send(vec![poll]);
                                    last_poll = std::time::Instant::now();
                                    // Listen long enough for the slave's response.
                                    thread::sleep(std::time::Duration::from_millis(15));
                                }
                            }
                            continue;
                        }
                        Err(RecvTimeoutError::Disconnected) => break,
                    };

                if !is_master {
                    let mut granted = false;
                    for _ in 0..1000 {
                        if submitter_stop.load(Ordering::Relaxed) {
                            break;
                        }
                        if submitter_opportunity.swap(false, Ordering::AcqRel) {
                            granted = true;
                            break;
                        }
                        thread::sleep(std::time::Duration::from_millis(1));
                    }
                    if !granted {
                        tracing::warn!("lr2021 slave got no poll; dropping a frame");
                        continue;
                    }
                }

                loop {
                    if submitter_stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let packets = {
                        let mut guard = submitter_link.lock().unwrap();
                        let Some(link) = guard.as_mut() else {
                            break;
                        };
                        if link.pending_len() > 0 {
                            None
                        } else {
                            match link.submit(&data, dst, now_ms()) {
                                Ok(packets) => Some(packets),
                                Err(e) => {
                                    tracing::warn!(error = %e, "lr2021 submit failed");
                                    None
                                }
                            }
                        }
                    };
                    if let Some(packets) = packets {
                        let _ = submitter_tx.send(packets);
                        break;
                    }
                    thread::sleep(std::time::Duration::from_millis(1));
                }

                // Give the peer a moment to send its ACK or its own frame
                // before the master starts the next message.
                if is_master {
                    thread::sleep(std::time::Duration::from_millis(3));
                }
            }
        }));

        // Reader: radio packets -> link -> ACKs / FIPS packets.
        let reader_link = Arc::clone(&link);
        let reader_stop = Arc::clone(&stop);
        let reader_ack_tx = ack_packets.clone();
        let reader_packet_tx = packet_tx.clone();
        let reader_opportunity = Arc::clone(&opportunity);
        self.threads.push(thread::spawn(move || {
            let mut bridge = reader;
            while !reader_stop.load(Ordering::Relaxed) {
                let frames = match bridge.read_frames(50) {
                    Ok(frames) => frames,
                    Err(e) => {
                        tracing::warn!(error = %e, "lr2021 serial read failed");
                        thread::sleep(std::time::Duration::from_millis(100));
                        continue;
                    }
                };
                for frame in frames {
                    if frame.kind != BridgeKind::Rx {
                        continue;
                    }
                    let Some(rx) = RxPayload::decode(&frame.payload) else {
                        continue;
                    };
                    let mut guard = reader_link.lock().unwrap();
                    let Some(link) = guard.as_mut() else {
                        continue;
                    };
                    match link.process(&rx.data, now_ms()) {
                        Ok(outcome) => {
                            // Any frame from the peer grants the slave one
                            // transmit opportunity.
                            reader_opportunity.store(true, Ordering::Release);
                            for ack in outcome.outbound {
                                let _ = reader_ack_tx.send(ack);
                            }
                            for (src, data) in outcome.delivered {
                                let addr = id_to_addr(src);
                                if reader_packet_tx
                                    .try_send(ReceivedPacket::new(transport_id, addr, data))
                                    .is_err()
                                {
                                    tracing::debug!("lr2021 packet channel full; dropping");
                                }
                            }
                        }
                        Err(e) => tracing::debug!(error = %e, "lr2021 rx drop"),
                    }
                }
            }
        }));

        // Retransmit / expiry timer.
        let timer_link = Arc::clone(&link);
        let timer_stop = Arc::clone(&stop);
        let timer_tx = tx_packets.clone();
        self.threads.push(thread::spawn(move || {
            let mut last_stats = std::time::Instant::now();
            while !timer_stop.load(Ordering::Relaxed) {
                thread::sleep(std::time::Duration::from_millis(10));
                let mut guard = timer_link.lock().unwrap();
                if let Some(link) = guard.as_mut() {
                    let packets = link.poll(now_ms());
                    if !packets.is_empty() {
                        let _ = timer_tx.send(packets);
                    }
                    if last_stats.elapsed() >= std::time::Duration::from_secs(1) {
                        last_stats = std::time::Instant::now();
                        let stats = link.stats().clone();
                        tracing::info!(
                            master = is_master,
                            frames_tx = stats.frames_tx,
                            frames_rx = stats.frames_rx,
                            acks_tx = stats.acks_tx,
                            acks_rx = stats.acks_rx,
                            acks_matched = stats.acks_matched,
                            acks_no_pending = stats.acks_no_pending,
                            acks_wrong_frag = stats.acks_wrong_frag,
                            acks_bad = stats.acks_bad,
                            retransmits = stats.retransmits,
                            dropped_tx = stats.dropped_tx,
                            dropped_rx = stats.dropped_rx,
                            crc_errors = stats.crc_errors,
                            pending = link.pending_len(),
                            reassembly = link.reassembly_len(),
                            "lr2021 link stats"
                        );
                    }
                }
            }
        }));

        self.state = TransportState::Up;
        Ok(())
    }
}

impl Transport for Lr2021Transport {
    fn transport_id(&self) -> TransportId {
        self.transport_id
    }

    fn transport_type(&self) -> &TransportType {
        &TransportType::LR2021
    }

    fn state(&self) -> TransportState {
        self.state
    }

    fn mtu(&self) -> u16 {
        self.mtu
    }

    fn start(&mut self) -> Result<(), TransportError> {
        if self.state == TransportState::Up {
            return Err(TransportError::AlreadyStarted);
        }
        self.state = TransportState::Starting;
        match self.start_inner() {
            Ok(()) => Ok(()),
            Err(err) => {
                self.state = TransportState::Failed;
                Err(err)
            }
        }
    }

    fn stop(&mut self) -> Result<(), TransportError> {
        self.stop.store(true, Ordering::Relaxed);
        for handle in self.threads.drain(..) {
            let _ = handle.join();
        }
        *self.link.lock().unwrap() = None;
        self.state = TransportState::Down;
        Ok(())
    }

    fn send(&self, addr: &TransportAddr, data: &[u8]) -> Result<(), TransportError> {
        if self.state != TransportState::Up {
            return Err(TransportError::NotStarted);
        }
        let dst = addr_to_id(addr)?;
        if data.len() > self.mtu as usize {
            return Err(TransportError::MtuExceeded {
                packet_size: data.len(),
                mtu: self.mtu,
            });
        }
        self.submit_tx
            .try_send((dst, data.to_vec()))
            .map_err(|_| TransportError::SendFailed("lr2021 submit queue full".to_string()))?;
        Ok(())
    }

    fn discover(&self) -> Result<Vec<DiscoveredPeer>, TransportError> {
        Ok(Vec::new())
    }

    fn auto_connect(&self) -> bool {
        self.config.auto_connect()
    }

    fn accept_connections(&self) -> bool {
        true
    }
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

/// Peer addresses cross the YAML/API boundary as UTF-8 strings. Use the same
/// canonical decimal form in both directions; interpreting the ASCII bytes as
/// a little-endian integer made `addr: "2"` become link id 0x32.
fn addr_to_id(addr: &TransportAddr) -> Result<u32, TransportError> {
    if addr.is_empty() {
        return Ok(fips_lr2021::link::BROADCAST_ID);
    }
    let text = addr.as_str().ok_or_else(|| {
        TransportError::SendFailed("LR2021 peer address must be decimal text".to_string())
    })?;
    let parsed = if let Some(hex) = text.strip_prefix("0x") {
        u32::from_str_radix(hex, 16)
    } else {
        text.parse::<u32>()
    };
    parsed.map_err(|_| {
        TransportError::SendFailed(format!(
            "invalid LR2021 peer address '{text}'; use a decimal id such as '2'"
        ))
    })
}

fn id_to_addr(id: u32) -> TransportAddr {
    TransportAddr::from_string(&id.to_string())
}

#[cfg(test)]
mod tests {
    use super::{addr_to_id, id_to_addr};
    use crate::transport::TransportAddr;

    #[test]
    fn peer_addresses_round_trip_decimal_link_ids() {
        assert_eq!(addr_to_id(&TransportAddr::from_string("2")).unwrap(), 2);
        assert_eq!(
            addr_to_id(&TransportAddr::from_string("0x00000002")).unwrap(),
            2
        );
        assert_eq!(id_to_addr(2).as_str(), Some("2"));
    }

    #[test]
    fn invalid_or_non_utf8_addresses_do_not_turn_into_ascii_ids() {
        assert!(addr_to_id(&TransportAddr::from_string("00000002")).is_ok()); // decimal
        assert_eq!(
            addr_to_id(&TransportAddr::from_string("00000002")).unwrap(),
            2
        );
        assert!(addr_to_id(&TransportAddr::from_string("2dd4d4b2")).is_err());
        assert!(addr_to_id(&TransportAddr::from_bytes(&[2, 0, 0, 0])).is_err());
    }
}
