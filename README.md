# mazebot-sim: AI training for an autonomous maze robot

**We trained a neural network with reinforcement learning (PPO) to help a
real maze robot drive faster. The training runs in a simulator we built from
measurements on the robot, with the robot's own C firmware in the loop. The
network is exported to integer-only C and runs on the robot's 8-bit
microcontroller.**

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/before-after-dark.gif">
    <img src="docs/images/before-after.gif" alt="A whole run in a 6 x 6 maze: before (left), and after the firmware fixes and the AI training (right)" width="800">
  </picture>
</p>

*The robot searches the maze (blue), picks up an object and drives back
(red). Orange rings are wall touches. Left: before, 4 touches. Right: after
our firmware fixes and AI training, none.*

| Area | What we used |
|---|---|
| **AI / machine learning** | Reinforcement learning, PPO, neural networks, PyTorch, Stable-Baselines3, Gymnasium, domain randomisation |
| **Embedded** | C, AVR ATmega1284P, fixed-point inference, PID control, state machines |
| **Simulation** | Python, software-in-the-loop, system identification, sensor modelling, parallel runs on all cores |
| **Ways of working** | Git, code review, CI with GitHub Actions, 157 automated tests |

## Results

Average over 100 test mazes, in simulation:

| | Before | After | |
|---|---|---|---|
| Time back, including penalties | 46.0 s | **26.9 s** | −41 % |
| Wall touches per finished run | 2.1 | **0.4** | −81 % |
| Runs finished | 88 % | **97 %** | |

Each wall touch adds 5 s, and a failed run counts as 120 s. The simulator
first helped us find and fix four problems in the firmware (46.0 → 27.6 s).
The AI then improved the fixed firmware further (27.6 → 26.9 s).

## How we trained the AI

- **Reinforcement learning:** the network learns by trial and error with
  PPO, over 7.5 million steps in random mazes.
- **Reward:** the competition's own score, so it is rewarded for driving
  fast and penalised for touching walls.
- **Control:** every 25 ms it reads 17 inputs, such as wall distances and
  heading error, and corrects the speed and steering of the PID controller.
- **Domain randomisation:** speed, grip, sensor noise and gyro drift change
  in every run, so the network cannot rely on one exact robot.
- **Fair evaluation:** separate mazes for training, validation and test.

### The network

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/network-dark.png">
    <img src="docs/images/network.png" alt="The network: 17 inputs, two hidden layers of 32 neurons with tanh, and 2 outputs, every trained weight drawn as a line" width="900">
  </picture>
</p>

*The trained network. Every line is one of its weights, blue positive and
orange negative, stronger the larger it is.*

- **Shape:** 17 inputs, two hidden layers of 32 neurons with tanh, and 2
  outputs: a speed and a steering correction added to the PID's motor
  commands.
- **Small on purpose:** 1 698 weights, 3.4 KB of flash. A network twice as
  wide needs about three times the computation and would not fit in the
  robot's 25 ms control step.
- **No floating point:** the weights are 16-bit integers (Q12), so the
  robot computes exactly the same answers as the simulator.
- **Fast enough:** one step takes 13 ms of the 25 ms on the 8 MHz
  ATmega1284P, with the inner multiply loop in AVR assembly.

## The simulator

<img src="docs/images/robot.png" alt="The robot" width="150" align="right">

- **Based on real measurements:** 34 of the model's values come from
  measurements on the robot. The rest are marked as estimates.
- **Real firmware in the loop:** the robot's own C code runs inside the
  simulator, with simulated sensors and motors around it.
- **Fast:** about 300 runs in 20 seconds.

## What the AI training revealed in the firmware

While training the AI, we saw that some failed runs came from the robot's
own firmware, not from the network. Tracing them in the simulator led us to
small bugs and room for improvement that we had not seen on the track:

1. **Gyro drift:** the heading is now corrected from the walls.
2. **Dead ends:** the robot turns towards the side with more room.
3. **Slow turns:** they are now about 20 % faster.
4. **Swinging at full speed:** the PID gain no longer grows with the speed.

## On the real track

We have run the fixes and the network on the real robot, and it drove the
track clearly faster than with the old firmware. As expected when moving from
simulation to reality, the gain was somewhat smaller than in the simulator.
Some of the simulator's values are still estimates, and more measurements on
the robot would close more of that gap. We did not time those runs, so the
numbers above are from the simulator.

## Run it

```
uv sync --extra rl --extra viz
uv run python -m experiments.view val:1280 --profile demon --start lift
```

More: [usage](docs/USAGE.md) · [design](docs/DESIGN.md) ·
[measurements](data/README.md) · [firmware fixes](firmware/README.md) ·
[all results](docs/reference.md)

## Authors

Damin Hadziselimovic and Jakob Gerell

The robot and its original firmware were built by our project team in the
course TSEA29 at Linköping University. The simulator, the AI training and the
firmware fixes are our own side project, done after the course.
