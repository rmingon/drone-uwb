#ifndef CONFIG_H
#define CONFIG_H

#define SSID     "NETGEAR41"
#define PASSWORD "royalgiant308"

#define SERVER_HOST_NAME "192.168.1.107"

#define UDP_PORT 7051

#define DW1000_PIN_SS  5
#define DW1000_PIN_RST 14

#define ANCHOR_ADDRESS      1
#define ANCHOR_IS_MAIN      1
#define ANCHOR_NEXT_ADDRESS 2

#define TAG_BLINK_RATE_MS 200

#define ANCHOR_PEERS {2, 3}

#define ANCHOR_SURVEY_PERIOD_MS 5000

#define ANCHOR_HEARTBEAT_MS 5000

#define RANGING_MAX_TAGS          4
#define RANGING_FIRST_TAG_ADDRESS 5

#define DW1000_ANTENNA_DELAY 16436

#define LED_GPIO       17
#define LED_COUNT      2
#define LED_BRIGHTNESS 30

#endif
