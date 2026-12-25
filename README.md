# Line Following Robot

Arduino code for a TI-RSLK robot that follows a black line, makes a 180° turn at the end of the track, and stops when it gets back to the start.

Personal best time: 9.36s

<img src="./track.jpg" alt="Line following robot track" width="300">

Equipment: TI-RSLK with the MSP-EXP432P401R Red LaunchPad (MSP432P401R) and 8 IR sensors

Required Arduino library: [ECE3 Library](ECE3_Library) (`ECE3.h`), included in this repo

## Arduino IDE Setup

1. Open **File > Preferences** (on macOS, **Arduino IDE > Settings**) and paste the following URL into **Additional Boards Manager URLs**. If you already have other URLs, add it on a new line.

   ```text
   https://raw.githubusercontent.com/Andy4495/TI_Platform_Cores_For_Arduino/main/json/package_energia_optimized_index.json
   ```

2. Click **OK**. Open **Tools > Board > Boards Manager**, search for `MSP432`, and install **Energia MSP432 EMT RED boards** version **5.30.0**.
3. Connect the LaunchPad over USB. Under **Tools > Board**, select the **MSP432P401R Red LaunchPad** from the Energia MSP432 EMT RED boards menu. Select its serial port under **Tools > Port**.
4. Copy the entire [ECE3_Library](ECE3_Library) folder into the `libraries` folder inside your Arduino sketchbook. You can find the sketchbook location in Preferences. The header should be at `libraries/ECE3_Library/src/ECE3.h`.
5. Restart Arduino IDE. If you downloaded the repo as a ZIP, rename the extracted folder from `linefollowingrobot-main` to `linefollowingrobot` so it matches the main sketch.

## IR Sensor Calibration

The values in [linefollowingrobot.ino](linefollowingrobot.ino) are for my robot. To get readings for a different robot or track, open the [calibration sketch](Alexiy_s_Calibration_Code_Harrys_Additions_20241028115035/Alexiy_s_Calibration_Code_Harrys_Additions_20241028115035.ino) and upload it to the LaunchPad.

1. Open the Serial Monitor at **9600 baud**, set the line ending to **Newline**, and wait for the countdown to finish.
2. Start with the line just outside the sensor array. Press Enter in the Serial Monitor to record a row.
3. Move the robot sideways a little at a time, pressing Enter at each position until the line has passed under all 8 sensors.

The first column is a position label. It starts at -40 and goes up by 4 every time you press Enter. The next 8 columns are the sensor readings from right to left, each averaged over 5 samples.

For each sensor, put the lowest reading in `minimums[]` and the difference between the highest and lowest readings in `maximums[]`. For example, if a sensor reads 567 on white and 2500 on black, use 567 and 1933. The code subtracts the minimum before scaling the reading.

## Running the Robot

Upload `linefollowingrobot.ino` and place the robot on the line. Press reset to start a run. The robot waits 2 seconds before moving.

- `sensorFusion()` scales each reading from 0 to 1000 and gives the outer sensors more weight. A value near 0 means the line is centered.
- `followLine()` uses a PD controller to adjust the left and right motor speeds. `kP` corrects for how far off center the robot is. `kD` accounts for how quickly that error is changing. The robot slows down as the error gets larger.
- `blackBarDetection()` checks for a wide black bar across the track. The first bar triggers `doDonut()` to turn the robot around. The robot drives forward for 250 ms to clear the bar, follows the line back, and stops at the next bar.
