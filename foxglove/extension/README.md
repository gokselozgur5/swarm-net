# Swarm-Net Foxglove Panel Extension

This read-only panel counts messages in the current Foxglove render frame for `/swarm/state`.

The bundled sources do not publish this topic, so the count stays at zero with those sources.

## Development

```bash
npm install
npm run build
npm run package
npm run local-install
```

## Layout

Import `../swarm-net-layout.json` in Foxglove Studio to load the 3D view, telemetry plots, and raw inspector.

FoxgloveBridge builds rosbridge payloads for `/swarm/poses`, `/swarm/tasks`, `/swarm/jam_zones`, and `/swarm/telemetry`. Plot fields come from `serialize_telemetry` (`avg_battery`, `mesh_connectivity_ratio`).

The live viewer topics `/swarm/scene` and `/tf` are a separate source and are not opened by this layout.
