#ifndef MAIN_HPP
#define MAIN_HPP

#include <stdio.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/string.h>
#include "wifi_secrets.h"

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){errorLoop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

#define BUTTON_PIN 21   // momentary switch to GND, uses the internal pull-up
#define LED_PIN    22   // LED in the button head

// Topics shared with path-assistant. NOTE the topic is "corridor_creator"
// (‑or) even though this firmware folder is spelled "corridor_creater";
// CorridorCreatorSubscriber.java is the authority, do not "fix" it here.
#define COMMAND_TOPIC "/corridor_creator"
#define ACK_TOPIC     "/corridor_ack"

#define COMMAND_START "start"
#define COMMAND_END   "end"

#define DEBOUNCE_MS         50    // mechanical switch settle time
#define PRESS_LOCKOUT_MS   500    // ignore further presses until the ack can round-trip
#define ACK_TIMEOUT_MS    1000    // 5 missed beats of the 5 Hz ack means the link is down
#define LINK_LOST_BLINK_MS 150    // LED blink period while the link is down

void microrosInit();
void setup();
void errorLoop();
void loop();

#endif
