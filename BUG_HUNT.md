# Bug hunt (practice branch)

This branch has six bugs planted on purpose, for debugging practice. They were
never in the real project. The working code is on `main`.

Each bug is one small change in `src/core`. The comments, the tests and
everything outside `src/core` are correct.

## Reports

1. **Easy.** "The robot turns too lazily and drifts to the outside of curves."
2. **Medium.** "It hits corners way too fast, as if it only sees them at the last
   second."
3. **Easy.** "A guard far away spots me instantly, but one right next to me takes
   ages."
4. **Medium.** "The autopilot doesn't always take the shortest way."
5. **Easy.** "The more crates I carry, the better it corners. Shouldn't it be the
   other way round?"
6. **Hard.** "I parked in a doorway and the shutter came down on top of me."

## Run it

    c++ -std=c++17 -O2 tools/hunt.cpp src/core/*.cpp -o hunt && ./hunt

`hunt` keeps score. GitHub runs it on every push to this branch too, so all six
fixed means a green tick.
