import { filter, merge, Subject } from "rxjs";
import { Anchor } from "./anchor";
import { Drone } from "./drone";
import "./http";
import { getAnchor, registerAnchor, touchAnchor } from "./network";
import { OTA_PORT, UDP_PORT } from "./ports";
import { noteReport, setSender, type AnchorOtaReport } from "./update";
import { $wsIncoming, wsPort } from "./ws";

export interface DronePosition {
  pitch: string;
  roll: string;
  yaw: string;
  throttle: number;
}

interface DroneConnection {
  eui: string;
}

interface AnchorConnection {
  address: number;
  main: boolean;
  next?: number;
  peers?: number[];
  version?: string;
  built?: string;
  hash?: string;
}

export interface AnchorTag {
  eui: string;
  address: number;
}

export interface AnchorRange {
  address: number;
  range: number;
  raw_range: number;
  rx_power: number;
  fp_power: number;
  los: boolean;
  altitude?: number;
  battery?: number;
}

type DataType = DroneConnection | AnchorConnection | AnchorRange | AnchorTag | AnchorOtaReport | DronePosition

interface Data<T> {
  uniq: string;
  data: T
  type: string
  ip: string
}

const udp = new Subject<Data<DataType>>();

await Bun.udpSocket({
  port: UDP_PORT,
  socket: {
    data(_socket, buf, _port, addr) {
      try {
        const data : Data<DataType> = JSON.parse(buf.toString())
        data.ip = addr
        udp.next(data);
      } catch {
      }
    }
  }
})

const listener = merge(udp, $wsIncoming)

const ofType = <T extends DataType>(type: string) =>
  filter((message: Data<DataType>): message is Data<T> => message.type === type)

const $anchorConnection = listener.pipe(ofType<AnchorConnection>("anchor"))
const $droneConnection = listener.pipe(ofType<DroneConnection>("drone"))
const $anchorTag = listener.pipe(ofType<AnchorTag>("tag"))
const $anchorRange = listener.pipe(ofType<AnchorRange>("range"))
const $anchorPeer = listener.pipe(ofType<AnchorRange>("peer"))
const $anchorOta = listener.pipe(ofType<AnchorOtaReport>("ota"))
const $dronePosition = listener.pipe(ofType<DronePosition>("position"))

const anchors = new Map<string, Anchor>()
const drones = new Map<string, Drone>()

const dronesByEui = new Map<string, Drone>()

$anchorConnection.subscribe(({uniq, ip, data}) => {
  const address = data?.address ?? 0
  const main = data?.main ?? false
  const known = anchors.get(uniq)

  if (known) {
    known.ip = ip
    known.address = address
    known.main = main
  } else {
    anchors.set(uniq, new Anchor(uniq, ip, address, main))
    console.log(`anchor ${uniq} is address ${address}${main ? " (main)" : ""}, ${anchors.size} known`)
  }

  const { next, peers, version, built, hash } = data ?? {}
  registerAnchor({id: uniq, ip, address, main, next, peers, version, built, hash})
})

$anchorOta.subscribe(({uniq, data}) => {
  touchAnchor(uniq)
  noteReport(getAnchor(uniq), data)
})

setSender((id, command) => anchors.get(id)?.udpSend(command))

$anchorTag.subscribe(({uniq, data}) => {
  const anchor = anchors.get(uniq)
  if (anchor)
    anchor.registerTag(data)
})

$anchorRange.subscribe(({uniq, data}) => {
  const anchor = anchors.get(uniq)
  if (!anchor) return
  touchAnchor(uniq)
  anchor.setRange(data)
})

$anchorPeer.subscribe(({uniq, data}) => {
  const anchor = anchors.get(uniq)
  if (!anchor) return
  touchAnchor(uniq)
  anchor.setPeerRange(data)
})

$droneConnection.subscribe(({uniq, ip, data}) => {
  const drone = new Drone(uniq, ip)
  drones.set(uniq, drone)
  if (data?.eui)
    dronesByEui.set(data.eui, drone)
  console.log(`drones ${drones.size}`)
})

$dronePosition.subscribe((position) => {
  const drone = drones.get(position.uniq)
  if (drone)
    drone.setPosition(position.data)
})

export { anchors, drones, dronesByEui }

console.log(`listening for anchors on udp ${UDP_PORT}, serving the interface on ws ${wsPort}, anchor firmware on http ${OTA_PORT}`)
