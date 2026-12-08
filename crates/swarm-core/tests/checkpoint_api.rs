use swarm_core::checkpoint::{Checkpoint, CheckpointStore};

#[test]
fn public_checkpoint_types_preserve_thread_and_string_contracts() {
    fn require_send_sync<T: Send + Sync>() {}
    require_send_sync::<Checkpoint>();
    require_send_sync::<CheckpointStore>();
    let record = Checkpoint {
        id: String::from("sample"),
        seq: 1,
        timestamp_ms: 0,
        checksum: 0,
        payload: vec![],
    };
    let id: String = record.id.clone();
    assert_eq!(id, "sample");
}
