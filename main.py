# `machine` provides Pico hardware interfaces; `dht` reads the DHT22 sensor.
# `time` provides delays and wrap-safe millisecond timers used by the program.
from machine import ADC, I2C, Pin, PWM
import dht
import time


LCD_ADDRESS = 0x27  # The LCD backpack listens for this address on the I2C bus.
LOW_MOISTURE_THRESHOLD = 30  # Below this percentage, the system raises an alert.
WATERING_DURATION_MS = 10000  # Ten seconds expressed in milliseconds.

# The LCD's PCF8574 I/O expander maps these bit positions to control pins.
# Setting a bit to 1 enables that function on the expander output.
LCD_BACKLIGHT = 0x08
LCD_ENABLE = 0x04
LCD_REGISTER_SELECT = 0x01


# Send LCD characters through the I2C-to-parallel adapter on the display.
# The Pico writes to a PCF8574 chip, which converts the data into LCD signals.
class LCD1602:
    """Minimal I2C driver for the Wokwi LCD1602's PCF8574 backpack."""

    def __init__(self, i2c, address):
        # Keep the bus and LCD address so every LCD command uses the same device.
        self.i2c = i2c
        self.address = address

        # The LCD needs this wake-up sequence before it can accept normal commands.
        # Three 0x30 nibbles reset its interface; 0x20 then selects four-bit mode.
        self._write_nibble(0x30)
        time.sleep_ms(5)
        self._write_nibble(0x30)
        time.sleep_us(150)
        self._write_nibble(0x30)
        self._write_nibble(0x20)

        self._command(0x28)  # Configure two lines with the standard 5x8 character font.
        self._command(0x08)  # Hide the display while the remaining settings are applied.
        self._command(0x01)  # Clear old characters from the LCD's display memory.
        time.sleep_ms(2)  # Clear-display takes longer than an ordinary LCD command.
        self._command(0x06)  # Advance the cursor after each character is written.
        self._command(0x0C)  # Turn the display on and leave the cursor invisible.

    def _write_nibble(self, value):
        # Bitwise OR turns on the backlight bit without changing the other bits.
        value |= LCD_BACKLIGHT
        # I2C updates the expander; an Enable pulse tells the LCD to latch the data.
        self.i2c.writeto(self.address, bytes((value,)))
        self.i2c.writeto(self.address, bytes((value | LCD_ENABLE,)))
        time.sleep_us(1)  # Give the short Enable pulse time to register.
        self.i2c.writeto(self.address, bytes((value & ~LCD_ENABLE,)))
        time.sleep_us(50)  # Allow the LCD to process this nibble before the next one.

    def _send(self, value, is_data=False):
        # The LCD is in four-bit mode, so each eight-bit value is sent in two halves.
        # RS is 1 for printable character data and 0 for LCD control commands.
        mode = LCD_REGISTER_SELECT if is_data else 0
        self._write_nibble((value & 0xF0) | mode)  # Send the high four bits first.
        self._write_nibble(((value << 4) & 0xF0) | mode)  # Then send the low four bits.

    def _command(self, value):
        # Send an instruction to the LCD rather than a character to display.
        self._send(value)

    # Select a display row, then write up to 16 characters to it.
    def write_line(self, row, text):
        # The HD44780 uses different display-memory starting addresses for its rows.
        address = 0x80 if row == 0 else 0xC0
        self._command(address)

        text = str(text)  # Convert numbers and other values into printable text.

        # A row has 16 cells: trim long text and pad short text to erase old content.
        if len(text) > 16:
            text = text[:16]
        else:
            text = text + (" " * (16 - len(text)))

        for character in text:
            # `ord` converts the character to the numeric code expected by the LCD.
            self._send(ord(character), is_data=True)


# Read the DHT22 and potentiometer, then store the latest values for other classes.
# In this simulation, potentiometer position stands in for soil moisture.
class SensorManager:
    """Reads the DHT22 and analog soil-moisture simulation input."""

    def __init__(self):
        # GP3 carries the DHT22's single-wire data signal.
        self.dht_sensor = dht.DHT22(Pin(3))
        # ADC (analog-to-digital converter) measures the potentiometer voltage on GP26/ADC0.
        self.soil_sensor = ADC(Pin(26))
        self.temperature = None  # No temperature value is available until the first good read.
        self.humidity = None
        self.soil_moisture = 0  # Updated by read_sensors() from the potentiometer position.
        self.dht_error_printed = False

    # Sample both sensors and save the results for the display and alert managers.
    def read_sensors(self):
        # read_u16() returns 0-65535; multiplying by 100 and dividing by 65535
        # scales that range to 0-100% (zero, midpoint, and maximum map accordingly).
        raw_soil_value = self.soil_sensor.read_u16()
        # int() removes the fractional part; a real soil probe would need calibration.
        raw_moisture = int(raw_soil_value * 100 / 65535)

        self.soil_moisture = raw_moisture

        try:
            # measure() must run before temperature() and humidity() are read.
            self.dht_sensor.measure()
            self.temperature = self.dht_sensor.temperature()
            self.humidity = self.dht_sensor.humidity()
            self.dht_error_printed = False
        except OSError as error:
            # A failed sample is marked unavailable so the display and alert can show an error.
            self.temperature = None
            self.humidity = None
            if not self.dht_error_printed:
                print("DHT22 read failed:", error)
                self.dht_error_printed = True


    # Return named sensor values so callers can identify each reading.
    def get_readings(self):
        return {
            "soil_moisture": self.soil_moisture,
            "temperature": self.temperature,
            "humidity": self.humidity,
        }


# Control the GP4 pump indicator and track the length of a watering run.
# The main loop calls update() so the controller can stop the run on time.
class IrrigationController:
    """Controls the pump indicator and limits each watering run."""

    def __init__(self, watering_duration_ms=WATERING_DURATION_MS):
        # GPIO means general-purpose input/output; GP4 is configured as an output.
        self.pump_led = Pin(4, Pin.OUT)
        self.pump_led.value(0)  # LOW keeps the pump indicator off at startup.
        self.watering_duration_ms = watering_duration_ms  # Defaults to 10,000 ms (10 seconds).
        self.is_watering = False  # Shared status used by the display and alert manager.
        self.is_automatic_run = False  # Distinguishes automatic watering from a manual run.
        self.watering_started_at = 0  # Stores the start tick for elapsed-time checks.

    # Start watering once; repeated calls do not restart an active timer.
    def start_watering(self, automatic=False):
        if not self.is_watering:
            self.pump_led.value(1)  # HIGH turns on the pump indicator LED.
            self.is_watering = True
            self.is_automatic_run = automatic
            self.watering_started_at = time.ticks_ms()  # Save the current MicroPython tick count.
            print("Watering...")

    # Turn off the indicator and clear the active state.
    def stop_watering(self):
        if self.is_watering:
            self.pump_led.value(0)  # LOW switches the pump indicator off.
            self.is_watering = False
            self.is_automatic_run = False

    # Check elapsed time and stop watering when the configured duration expires.
    def update(self):
        if self.is_watering:
            # ticks_ms() is a wrapping counter; ticks_diff() handles wraparound safely.
            elapsed = time.ticks_diff(
                time.ticks_ms(), self.watering_started_at
            )
            if elapsed >= self.watering_duration_ms:
                self.stop_watering()
                print("Completed")


# Store the current operating mode for button handling and display.
class ModeManager:
    """Tracks whether the system is in automatic or manual mode."""

    def __init__(self):
        self.mode = "AUTO"  # Start in AUTO; the main loop manages automatic watering.

    # Toggle between AUTO and MANUAL after a debounced mode-button press.
    def switch_mode(self):
        if self.mode == "AUTO":
            self.mode = "MANUAL"
        else:
            self.mode = "AUTO"
        print("Mode changed to", self.mode)

    # Restore the default mode when the reset button is pressed.
    def set_automatic(self):
        self.mode = "AUTO"

    # Let the main loop check the current mode with a simple True/False result.
    def is_automatic(self):
        return self.mode == "AUTO"


# Poll one button and ignore rapid electrical changes caused by contact bounce.
# Pull-up wiring reads HIGH when idle and LOW while the button is pressed.
class Button:
    """A polled button with a small debounce interval."""

    def __init__(self, gpio_pin, debounce_ms=50):
        # Pin.IN reads the signal; Pin.PULL_UP provides a defined HIGH idle level.
        self.pin = Pin(gpio_pin, Pin.IN, Pin.PULL_UP)
        self.debounce_ms = debounce_ms  # How long a new level must remain steady.
        self.last_reading = self.pin.value()  # Latest raw electrical level: 1=idle, 0=pressed.
        self.stable_state = self.last_reading  # Last level confirmed after the debounce delay.
        self.last_change_time = time.ticks_ms()  # Tick count when the raw level last changed.

    # Return True once for a stable press, not on every loop while it is held down.
    def was_pressed(self):
        reading = self.pin.value()  # Sample without waiting, so other tasks keep running.
        now = time.ticks_ms()

        if reading != self.last_reading:
            # Start the debounce timer again whenever the raw input changes.
            self.last_reading = reading
            self.last_change_time = now

        # ticks_diff() measures time safely; accept the level only after it stays steady.
        if time.ticks_diff(now, self.last_change_time) >= self.debounce_ms:
            if reading != self.stable_state:
                self.stable_state = reading
                # The pull-up wiring makes 0 the pressed state and 1 the released state.
                return reading == 0

        return False


# Format sensor readings and operating state as two short LCD lines.
# This class receives values from SensorManager and status from the controllers.
class LCDDisplayManager:
    """Formats system readings and status for the 16x2 LCD."""

    def __init__(self, lcd):
        self.lcd = lcd  # Reuse the low-level LCD driver instead of sending I2C here.

    # Refresh the LCD using the newest readings, mode, and pump state.
    def update(self, readings, mode, is_watering, freeze=False, warning=""):
        temperature = readings["temperature"]
        humidity = readings["humidity"]

        if temperature is None:
            temperature_text = "--"  # Dashes make a failed or missing reading visible.
        else:
            temperature_text = str(int(round(temperature)))  # Round to fit the 16-column row.

        if humidity is None:
            humidity_text = "---"
        else:
            humidity_text = str(int(round(humidity)))

        if freeze:
            first_line = "FREEZE ALERT"
        elif warning:
            first_line = warning
        else:
            # {:3d} reserves three characters so soil values align for 0-100%.
            first_line = "Soil:{:3d}% T:{}C".format(
                readings["soil_moisture"], temperature_text
            )
        mode_letter = "A" if mode == "AUTO" else "M"  # Short labels save display space.
        watering_status = "WATER" if is_watering else "IDLE"  # Show pump activity at a glance.
        second_line = "H:{}% {} {}".format(
            humidity_text, mode_letter, watering_status
        )

        # The LCD driver uses zero-based row numbers: 0 is top, 1 is bottom.
        self.lcd.write_line(0, first_line)
        self.lcd.write_line(1, second_line)


# Choose RGB colors and buzzer output from sensor readings and watering state.
# The common-anode LED turns on with LOW; the passive buzzer needs PWM.
class AlertManager:
    """Controls the common-anode RGB LED and passive buzzer."""

    def __init__(self):
        # Configure each RGB channel as an output on its assigned Pico GPIO.
        self.red_led = Pin(9, Pin.OUT)  # Red channel: GP9.
        self.green_led = Pin(10, Pin.OUT)  # Green channel: GP10.
        self.blue_led = Pin(11, Pin.OUT)  # Blue channel: GP11.
        self.buzzer = PWM(Pin(12))  # PWM output to the passive buzzer: GP12.
        self.buzzer.freq(1000)  # PWM frequency sets the buzzer tone pitch to 1 kHz.
        self.buzzer.duty_u16(0)  # A zero duty cycle means no tone at startup.
        self._set_color(False, False, False)

    # Turn each requested color on or off; False means that channel is off.
    def _set_color(self, red, green, blue):
        # Common-anode LEDs share a positive connection, so GPIO LOW sinks current.
        self.red_led.value(0 if red else 1)
        self.green_led.value(0 if green else 1)
        self.blue_led.value(0 if blue else 1)

    # Play a short tone when a new watering run begins.
    def beep_on_watering_start(self):
        self.buzzer.duty_u16(32768)
        time.sleep_ms(150)
        self.buzzer.duty_u16(0)

    def beep_alert(self):
        self.buzzer.duty_u16(32768)
        time.sleep_ms(150)
        self.buzzer.duty_u16(0)

    def set_green(self):
        self._set_color(False, True, False)

    def set_blue(self):
        self._set_color(False, False, True)

    def set_red(self):
        self._set_color(True, False, False)

    def set_buzzer_off(self):
        self.buzzer.duty_u16(0)

    # Report sensor and watering conditions; the main loop makes watering decisions.
    def update(self, readings, is_watering, freeze=False):
        soil_is_low = readings["soil_moisture"] < LOW_MOISTURE_THRESHOLD
        # A missing temperature or humidity means the latest DHT22 read failed.
        sensor_error = (
            readings["temperature"] is None or readings["humidity"] is None
        )

        # Sensor errors take priority; otherwise show watering, low moisture, or normal state.
        if freeze or sensor_error:
            self._set_color(True, False, False)
        elif is_watering:
            self._set_color(False, False, True)
        elif soil_is_low:
            self._set_color(True, False, False)
        else:
            self._set_color(False, True, False)

        # duty_u16 controls PWM strength: 32768 is about half duty, 0 is silent.
        # The buzzer alerts for low moisture or a failed DHT22 reading.
        if freeze or sensor_error:
            self.buzzer.duty_u16(32768)
        else:
            self.buzzer.duty_u16(0)


# Initialize the hardware and coordinate the managers in a polling loop.
# Sensor readings and button state are passed to the display and alert managers.
def main():
    # I2C is a shared two-wire bus: GP0 carries SDA data and GP1 carries SCL clock.
    i2c = I2C(0, scl=Pin(1), sda=Pin(0), freq=100000)
    found_addresses = i2c.scan()  # Find I2C devices and confirm the LCD address.
    print("I2C devices found:", [hex(address) for address in found_addresses])
    if LCD_ADDRESS not in found_addresses:
        # Stop with a clear error rather than writing to a missing display.
        raise OSError("LCD at I2C address 0x27 was not found")

    # Create the LCD driver first, then pass it to the higher-level display manager.
    lcd_driver = LCD1602(i2c, LCD_ADDRESS)
    # Each manager owns one task so sensor, watering, mode, display, and alert work stay separate.
    sensor_manager = SensorManager()
    irrigation_controller = IrrigationController()
    mode_manager = ModeManager()
    display_manager = LCDDisplayManager(lcd_driver)
    alert_manager = AlertManager()

    # Each button connects its GPIO input to ground when pressed; Button enables pull-ups.
    mode_button = Button(6)  # Mode button: GP6.
    water_button = Button(7)  # Manual Water button: GP7.
    reset_button = Button(8)  # Reset button: GP8.
    # A cycle is re-armed only after the soil reading reaches the threshold again.
    automatic_cycle_armed = True
    automatic_state = "MONITOR"
    automatic_attempts = 0
    checking_updates = 0
    freeze_alert_active = False
    lcd_warning = ""

    # Read once at startup so the first LCD update does not wait for the interval.
    sensor_manager.read_sensors()
    readings = sensor_manager.get_readings()  # Pass the same named values to both managers.
    temperature = readings["temperature"]
    freeze_alert_active = temperature is not None and temperature <= 0
    if temperature is None:
        lcd_warning = "TEMP UNAVAILABLE"
        alert_manager.set_red()
        alert_manager.buzzer.duty_u16(32768)
    else:
        lcd_warning = "FREEZE ALERT" if freeze_alert_active else ""
        alert_manager.update(
            readings, False, freeze_alert_active
        )
    display_manager.update(
        readings,
        mode_manager.mode,
        False,
        freeze_alert_active,
        lcd_warning
    )
    # Remember the sample time; the DHT22 should not be read more often than every two seconds.
    last_sensor_read = time.ticks_ms()

    temperature = readings["temperature"]
    temperature_text = "--" if temperature is None else "{}°C".format(int(round(temperature)))
    print("Smart Irrigation")
    print("Moisture: {}%".format(readings["soil_moisture"]))
    print("Temp: {}".format(temperature_text))
    print("Pump: {}".format("ON" if irrigation_controller.is_watering else "OFF"))
    print("Mode: {}".format(mode_manager.mode))
    print("==============")

    last_status_report = time.ticks_ms()

    def print_system_status():
        status_temperature = readings["temperature"]
        status_temperature_text = (
            "--"
            if status_temperature is None
            else "{}°C".format(int(round(status_temperature)))
        )
        print()
        print("--- System Update ---")
        print("Moisture: {}%".format(readings["soil_moisture"]))
        print("Temp: {}".format(status_temperature_text))
        print("Pump: {}".format(
            "ON" if irrigation_controller.is_watering else "OFF"
        ))
        print("Mode: {}".format(mode_manager.mode))

    # Polling means the program repeatedly checks inputs instead of using hardware interrupts.
    while True:
        # Only rewrite the LCD and indicators after a button, timer, or sensor state changes.
        display_needs_update = False
        sensor_updated = False
        now = time.ticks_ms()

        if mode_button.was_pressed():
            # A confirmed button press toggles the selected operating mode.
            mode_manager.switch_mode()
            # Do not let an automatic run continue after switching into MANUAL mode.
            if not mode_manager.is_automatic() and irrigation_controller.is_automatic_run:
                irrigation_controller.stop_watering()
                if automatic_state == "WATERING":
                    automatic_state = "MONITOR"
            display_needs_update = True

        if water_button.was_pressed():
            temperature = readings["temperature"]
            temperature_invalid = temperature is None or temperature <= 0
            if temperature_invalid:
                if temperature is None:
                    lcd_warning = "TEMP UNAVAILABLE"
                    print("Temperature unavailable: watering disabled")
                else:
                    lcd_warning = "FREEZE ALERT"
                    print("FREEZE ALERT: watering disabled")
                alert_manager.set_red()
                alert_manager.beep_alert()
            elif mode_manager.is_automatic():
                # This version permits manual watering only in MANUAL mode.
                print("Switch to manual mode to start watering")
            else:
                # The controller turns GP4 on and starts its 10-second timer.
                was_watering = irrigation_controller.is_watering
                irrigation_controller.start_watering()
                if not was_watering and irrigation_controller.is_watering:
                    alert_manager.beep_on_watering_start()
                display_needs_update = True

        if reset_button.was_pressed():
            # Reset stops an active watering run and restores the default AUTO mode.
            irrigation_controller.stop_watering()
            mode_manager.set_automatic()
            # Require moisture recovery before another automatic run can start.
            if readings["soil_moisture"] >= LOW_MOISTURE_THRESHOLD:
                automatic_cycle_armed = True
            else:
                automatic_cycle_armed = False
            automatic_state = "MONITOR"
            automatic_attempts = 0
            checking_updates = 0
            lcd_warning = ""
            alert_manager.set_buzzer_off()
            print("System reset")
            display_needs_update = True

        # Compare before and after update() to detect when the timed run has ended.
        was_watering = irrigation_controller.is_watering
        was_automatic_run = irrigation_controller.is_automatic_run
        irrigation_controller.update()
        if was_watering != irrigation_controller.is_watering:
            display_needs_update = True
            if was_automatic_run and not irrigation_controller.is_watering:
                automatic_state = "CHECKING"
                checking_updates = 0
                alert_manager.set_red()
                alert_manager.set_buzzer_off()

        if time.ticks_diff(now, last_sensor_read) >= 2000:
            # Read both sensors; the DHT22 requires about two seconds between samples.
            sensor_manager.read_sensors()
            readings = sensor_manager.get_readings()  # Update the values shared with display/alerts.
            last_sensor_read = now
            display_needs_update = True
            sensor_updated = True

        if time.ticks_diff(now, last_status_report) >= 10000:
            print_system_status()
            last_status_report = now

        temperature = readings["temperature"]
        temperature_invalid = temperature is None or temperature <= 0
        freeze_active = temperature is not None and temperature <= 0

        if temperature_invalid:
            if irrigation_controller.is_watering:
                irrigation_controller.stop_watering()
                display_needs_update = True
            if temperature is None:
                if lcd_warning != "TEMP UNAVAILABLE":
                    print("Temperature unavailable: watering disabled")
                    alert_manager.beep_alert()
                lcd_warning = "TEMP UNAVAILABLE"
            else:
                if lcd_warning != "FREEZE ALERT":
                    print("FREEZE ALERT: watering disabled")
                    alert_manager.beep_alert()
                lcd_warning = "FREEZE ALERT"
            freeze_alert_active = True
            automatic_state = "MONITOR"
            automatic_attempts = 0
            checking_updates = 0
            automatic_cycle_armed = False
            alert_manager.set_red()
        else:
            if freeze_alert_active:
                print("Temperature above 0C: watering enabled")
            freeze_alert_active = False
            if lcd_warning in ("FREEZE ALERT", "TEMP UNAVAILABLE"):
                lcd_warning = ""
            automatic_cycle_armed = True
            if automatic_state == "CHECK_FAILED":
                automatic_state = "MONITOR"
                automatic_attempts = 0
                checking_updates = 0

        if not temperature_invalid and mode_manager.is_automatic():
            if (
                sensor_updated
                and automatic_state == "CHECKING"
                and not irrigation_controller.is_watering
            ):
                if readings["soil_moisture"] >= LOW_MOISTURE_THRESHOLD:
                    automatic_state = "MONITOR"
                    automatic_attempts = 0
                    checking_updates = 0
                    automatic_cycle_armed = True
                    lcd_warning = ""
                    alert_manager.set_green()
                else:
                    checking_updates += 1
                    if checking_updates >= 3:
                        if automatic_attempts >= 3:
                            automatic_state = "CHECK_FAILED"
                            lcd_warning = "CHECK MOISTURE"
                            alert_manager.set_red()
                            alert_manager.beep_alert()
                        else:
                            alert_manager.beep_alert()
                            irrigation_controller.start_watering(automatic=True)
                            if irrigation_controller.is_watering:
                                automatic_attempts += 1
                                automatic_state = "WATERING"
                                automatic_cycle_armed = False
                                alert_manager.set_blue()
                                display_needs_update = True
                            checking_updates = 0
            elif (
                automatic_state == "MONITOR"
                and automatic_cycle_armed
                and readings["soil_moisture"] < LOW_MOISTURE_THRESHOLD
                and not irrigation_controller.is_watering
            ):
                alert_manager.beep_alert()
                irrigation_controller.start_watering(automatic=True)
                if irrigation_controller.is_watering:
                    automatic_attempts = 1
                    automatic_state = "WATERING"
                    automatic_cycle_armed = False
                    alert_manager.set_blue()
                    display_needs_update = True

        if not temperature_invalid and readings["soil_moisture"] >= LOW_MOISTURE_THRESHOLD:
            if not irrigation_controller.is_watering and automatic_state in ("MONITOR", "CHECK_FAILED"):
                alert_manager.set_green()

        if display_needs_update:
            # Pass current readings and state to the display and indicator managers.
            readings = sensor_manager.get_readings()
            display_manager.update(
                readings,
                mode_manager.mode,
                irrigation_controller.is_watering,
                freeze_active,
                lcd_warning
            )
            alert_manager.update(
                readings,
                irrigation_controller.is_watering,
                freeze_active
            )

        # A short pause reduces CPU use while keeping button response timely.
        time.sleep_ms(50)


main()  # Run initialization and the main control loop when this file starts.