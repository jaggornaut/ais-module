# ais-module

AIS receiver and decoder that tracks marine traffic on the VHF maritime band, merges the position and static reports of each vessel, and publishes structured JSON data to an MQTT broker.

Part of the **[JSignal](https://github.com/jaggornaut/jsignal)** ecosystem: [jsignal-be](https://github.com/jaggornaut/jsignal-be) records the published traffic to PostgreSQL and [jsignal-fe](https://github.com/jaggornaut/jsignal-fe) visualizes it live and as replayable history. This module also works standalone with any MQTT consumer.

## Dependencies

| Library | Purpose |
|---------|---------|
| [rtl-sdr](https://osmocom.org/projects/rtl-sdr/wiki) | RTL-SDR device driver |
| [paho.mqtt.c](https://github.com/eclipse/paho.mqtt.c) | MQTT C client |
| [paho.mqtt.cpp](https://github.com/eclipse/paho.mqtt.cpp) | MQTT C++ client |
| [yaml-cpp](https://github.com/jbeder/yaml-cpp) | YAML configuration parsing |
| [nlohmann/json](https://github.com/nlohmann/json) | JSON serialization |
| [ais-cpp-lib](https://github.com/jaggornaut/ais-cpp-lib) | AIS message decoding |

## Build

```bash
git clone --recurse-submodules https://github.com/jaggornaut/ais-module.git
cd ais-module
mkdir build && cd build
cmake ..
make
```

## Configuration

Copy the example config and edit it with your MQTT broker address:

```bash
mkdir -p ~/.config/jsignal
cp config.example.yaml ~/.config/jsignal/ais-module.yaml
```

Edit `~/.config/jsignal/ais-module.yaml`:

```yaml
sdr_settings:
  device_index: 0
  center_frequency: 162000000    # 162 MHz, between AIS channels A and B
  sample_rate: 1536000           # must be a multiple of 96000
  tuner_gain: auto               # "auto", or gain in tenths of dB
  rtl_agc: true                  # RTL2832 digital AGC

vessel_settings:
  expiry_seconds: 900            # drop vessels unseen for this long

mqtt_settings:
  broker_address: "tcp://127.0.0.1:1883"
  client_id: "ais_processor_instance"
  topic_base: "ais/vessel/"
```

No reference position is needed: AIS reports absolute coordinates, so there is no CPR step.

## Usage

### Native

```bash
./build/ais-module ~/.config/jsignal/ais-module.yaml
```

### Docker Compose

```bash
mkdir -p config
cp config.example.yaml config/ais-module.yaml
docker compose up -d
```

### Listening to MQTT messages

To test the output published on the MQTT topic, subscribe with `mosquitto_sub`:

```bash
mosquitto_sub -h 127.0.0.1 -t ais/vessel/# -v
```

Each decoded vessel is published to `ais/vessel/<MMSI>` as JSON:

```json
{
  "mmsi": "369190000",
  "vessel_name": "MT.MITCHELL",
  "call_sign": "WDA9674",
  "latitude": 47.6021,
  "longitude": -122.3612,
  "sog_kts": 12.3,
  "cog_deg": 245.1,
  "heading_deg": 243,
  "nav_status": "under way using engine",
  "ship_type": "other",
  "ship_type_code": 99,
  "destination": "SEATTLE",
  "draught_m": 6.0,
  "imo": 6710932,
  "last_seen_ms": 1785769675525
}
```
