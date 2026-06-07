## Goal
This challenge will walk you through basics of Odometry. This is a common method that robots use to keep track of their position as they move throughout a space.

## Setup
Create a folder for your new sketch and an `ardMain.cpp` inside it. Open this folder in VS Code, and populate your `.cpp` file with the following skeleton code:
```cpp
#include <mosscap/challenge2.h>

#include <Encoder.h>
#include <Motor.h>

Motor left(11, 10, 12);
Motor right(21, 20, 22);

Encoder leftEncoder(15, 16);
Encoder rightEncoder(25, 26);

TelemetryPosition pose;

void setup() {}

void loop() {}
```
You may notice that we now have more than just motors in our sketch. Read on to discover what these new lines mean!

## New Hardware: Encoders
Our little differential-drive robot now has encoders attached to its wheels! Encoders are small devices that keep track of how much our wheels have rotated. We can use this information, along with some math, to estimate where our robot is after we move.

These encoders report position in "counts". A full rotation of our wheels is equivalent to 1500 encoder counts for our hardware here. To read this data from our encoders we can use their `read()` or `readAndReset()` methods.
- `read()` Will return the total number of encoder counts since the simulation started.
- `readAndReset()` will return the number of counts since the last time `readAndReset()` was called. Note that this will not change the number returned by `read()`.

The second method is useful because we often only want the change in the encoder counts since we last checked. These encoders will be central to our Odometry calculations, but we need some more information to be able to use their data effectively.

## New Tool: `TelemetryPosition`
You may have also noticed that this skeleton code has a `TelemetryPosition` object included as well. This object is how we will keep track of the position of our robot. The general idea is that we will use the readings from our encoders to update our position a few times per second, we will store our updated position in this `pose` object.

Our `pose` has 3 pairs of functions that will be useful in this endeavor:
- `getX()` & `setX()`: These allow us to access and modify the $x$ component of the robot's estimated position.
- `getY()` & `setY()`: Similarly, these allow us to access and modify the $y$ component of the robot's estimated position.
- `getTheta()` & `setTheta()`: These allow us to access and modify the angle ($\theta$) of the robot's estimated position.

You may be wondering at this point: "Why use this special class? Why not just have 3 `double`s above `setup()` to keep track of this?" Those are very astute questions! This `TelemetryPosition` class actually has some secret sauce that allows it to be displayed in the simulator's `Telemetry` window. This way, you can compare your code's estimated position against the robot's actual position in the simulator easily, without having to write a bunch of `Serial.println()` statements to check if everything is working correctly.

We certainly could just use 3 regular `double`s to do the same thing and, if we were uploading code to a real robot, that is exactly what we would do! Because we are working purely in a simulated environment, however, we can use features like this to make our lives much easier.

As we will come to learn in later challenges, these types of features will be invaluable for understanding and learning about the systems we write. Indeed, features like these are why simulation is such a powerful tool in robotics at all.

## Code structure
There are two primary components to our code:
1. Odometry calculation. We'll want to implement a function that we can call repeatedly (possibly in `loop()`) that will update our estimated position.
2. Robot movement. To see if our calculations are correct, we'll have to implement some code that actually moves the robot around. We've done this a couple of times already, so we'll mainly stick to the odometry stuff here.

Our basic structure will be along the lines of:
```cpp
/* Includes and hardware objects */
void updatePosition() {
    // Math!
}

void setup() {
    // Buttons to move the robot around (forward, left, and right)
    pinMode(1, INPUT);
    pinMode(2, INPUT);
    pinMode(3, INPUT);
}

void loop() {
    // Call our function to update our position
    updatePosition();

    // Movement code
    if (digitalRead(1)) {
        left.run(255);
        right.run(255);
    } else if (digitalRead(2)) {
        left.run(-255);
        right.run(255);
    } else if (digitalRead(3)) {
        left.run(255);
        right.run(-255);
    } else {
        left.run(0);
        right.run(0);
    }
}
```
## Implementing `updatePosition()`
And so, we come to the meat of this challenge: How do we use readings from our encoders to figure out how much the robot has moved?