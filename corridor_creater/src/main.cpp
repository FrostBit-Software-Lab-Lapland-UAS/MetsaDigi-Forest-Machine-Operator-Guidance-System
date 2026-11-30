/*
 * Corridor start/stop button.
 *
 * Publishes "start" / "end" on /corridor_creator when the button is pressed,
 * and lights the button's LED from the /corridor_ack heartbeat published by
 * path-assistant.
 *
 * Which command a press sends is decided by the ack, not by a local toggle
 * flag: the server is the single source of truth, so the button re-syncs by
 * itself after a reset or a lost connection instead of drifting out of phase.
 */

#include <string.h>
#include "main.hpp"

rcl_publisher_t publisher;
rcl_subscription_t subscriber;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

std_msgs__msg__String command_msg;
std_msgs__msg__Bool ack_msg;
static char command_buffer[16]; // micro-ROS strings need caller-owned storage

// Last state reported by the server, and when it last said anything.
bool recording = false;
unsigned long lastAckMillis = 0;

// Button debouncing.
int lastReading = HIGH;
int stableState = HIGH;
unsigned long lastChangeMillis = 0;
unsigned long lastPressMillis = 0;

void ackCallback(const void *msgin) {
  const std_msgs__msg__Bool *msg = (const std_msgs__msg__Bool *)msgin;
  recording = msg->data;
  lastAckMillis = millis();
}

void microrosInit() {
  // in platformio.ini, set the board_microros_transport variable to wifi or serial depending on transport mode you want to use
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, agent_ip, agent_port); // microros over wifi
  // set_microros_transports(); // microros over serial
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "corridor_creator_esp32_node", "", &support));

  // Reliable: losing a start/end command would leave the corridor in the wrong state.
  RCCHECK(rclc_publisher_init_default(&publisher, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), COMMAND_TOPIC));

  // Best effort: the ack is a 5 Hz heartbeat, the next one is always moments away.
  RCCHECK(rclc_subscription_init_best_effort(&subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), ACK_TOPIC));

  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &ack_msg,
      &ackCallback, ON_NEW_DATA));

  command_msg.data.data = command_buffer;
  command_msg.data.capacity = sizeof(command_buffer);
  command_msg.data.size = 0;
}

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  microrosInit();
}

void errorLoop() {
  static int retryCount = 0;
  retryCount++;
  delay(2000);

  if (retryCount > 5) {
    Serial.println("[ERROR LOOP] Too many retries, halting or resetting system...");
    // force a system reset and try again
    ESP.restart();
  }
  else {
    microrosInit();
  }
}

void publishCommand(const char *command) {
  snprintf(command_buffer, sizeof(command_buffer), "%s", command);
  command_msg.data.size = strlen(command_buffer);
  RCSOFTCHECK(rcl_publish(&publisher, &command_msg, NULL));
  Serial.printf("[BUTTON] published '%s'\n", command);
}

/* Debounced falling edge: the switch pulls the pin to GND when pressed. */
void handleButton() {
  int reading = digitalRead(BUTTON_PIN);
  unsigned long now = millis();

  if (reading != lastReading) {
    lastChangeMillis = now;
    lastReading = reading;
  }
  if ((now - lastChangeMillis) < DEBOUNCE_MS || reading == stableState) {
    return; // still bouncing, or nothing actually changed
  }
  stableState = reading;

  if (stableState != LOW) {
    return; // released, not pressed
  }
  if ((now - lastPressMillis) < PRESS_LOCKOUT_MS) {
    return; // too soon: the ack from the previous press has not come back yet
  }
  lastPressMillis = now;

  // The ack tells us what the server thinks it is doing, so send the opposite.
  publishCommand(recording ? COMMAND_END : COMMAND_START);
}

/* Solid while recording, dark while idle, blinking when the ack has gone quiet. */
void updateLed() {
  unsigned long now = millis();

  if (lastAckMillis == 0 || (now - lastAckMillis) > ACK_TIMEOUT_MS) {
    digitalWrite(LED_PIN, ((now / LINK_LOST_BLINK_MS) % 2) ? HIGH : LOW);
    return;
  }
  digitalWrite(LED_PIN, recording ? HIGH : LOW);
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)); // service the ack subscription
  handleButton();
  updateLed();
}
