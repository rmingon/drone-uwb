import type { AnchorRange, AnchorTag } from ".";
import { getAnchor, setPeerLink } from "./network";
import { UDP_PORT } from "./ports";
import { registerTagAddress, resolveTagAddress, setRange } from "./ranging";
import { setTelemetry } from "./telemetry";

const client = await Bun.udpSocket({});

export class Anchor {
  id: string;
  ip: string;
  address: number;
  main: boolean;

  constructor(id: string, ip: string, address = 0, main = false) {
    this.id = id;
    this.ip = ip;
    this.address = address;
    this.main = main;
  }

  reboot() {
    this.udpSend({ reboot: true });
  }

  setAntennaDelay(antennaDelay: number) {
    this.udpSend({ antenna_delay: antennaDelay });
  }

  registerTag({ eui, address }: AnchorTag) {
    registerTagAddress(address, eui);
  }

  setRange(range: AnchorRange) {
    const tag = resolveTagAddress(range.address);
    if (!tag) {
      return;
    }

    setRange({
      anchor: this.id,
      tag,
      distance: range.range,
      rawDistance: range.raw_range,
      rxPower: range.rx_power,
      fpPower: range.fp_power,
      los: range.los,
      at: Date.now(),
    });

    setTelemetry(tag, range);
  }

  setPeerRange(range: AnchorRange) {
    const self = getAnchor(this.id);
    if (!self) return;
    setPeerLink(self.address, range.address, range.range, range.los);
  }

  udpSend(data: {}) {
    client.send(JSON.stringify(data), UDP_PORT, this.ip);
  }
}
