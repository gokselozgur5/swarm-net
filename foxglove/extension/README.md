# Swarm-Net Foxglove Panel Extension

Lightweight Foxglove Studio panel extension for monitoring `/swarm/state` and dispatching swarm-net control actions.

## Development

```bash
npm install
npm run build
npm run package
npm run local-install
```

## Layout

Import `../swarm-net-layout.json` in Foxglove Studio to load the 3D view, telemetry plots, and raw inspector.

The reference sample: FoxgloveBridge publishes `/swarm/poses`, `/swarm/tasks`, `/swarm/jam_zones`, and `/swarm/telemetry`. Plot fields come from `serialize_telemetry` (`avg_battery`, `mesh_connectivity_ratio`).

The live viewer topics `/swarm/scene` and `/tf` are a separate source and are not opened by this layout.
