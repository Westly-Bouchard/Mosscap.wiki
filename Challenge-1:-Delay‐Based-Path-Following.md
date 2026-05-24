## Goal
By the end of this challenge, you will have written a system that can drive our simple tank robot to a pre-programmed series of points along a path.

## Setup

Alright, lets get started!

First thing's first, create a folder and an `ardMain.cpp` for a new sketch. You can fill this with the same skeleton code from the [Getting Started](https://github.com/Westly-Bouchard/Mosscap/wiki/Getting-Started) page:
```cpp
#include <mosscap/challenge1.h>

void setup() {}

void loop() {}
```
Note that instead of including `mosscap/defaultTank.h` we've instead included `mosscap/challenge1.h`. This file configures the simulator slightly differently, adding a path to the 'floor' below the robot and providing the list of locations that the robot must travel to.

> Before moving on, remember to run `Mosscap: Initialize Environment` to make those red squiggles go away!

### A closer look at our new environment

Before we dive in any deeper, let's take a moment to understand how the simulator is set up for this challenge.

Similarly to the Getting Started example, our motors and button are on the following pins:
- The left motor is put on pins `11, 10, 12`
- The right motor is put on pins `21, 20, 21`
- The button is wired to pin `1`

Additionally, we also now have access to a set of points that we must drive to. Our robot starts at `(0.6,0.75)` (measured from the bottom left corner).