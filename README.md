# C++ SLAM Simulator

![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)

A C++ simulator for SLAM (Simultaneous Localization and Mapping) — estimating a moving robot's pose while building a map of its environment from simulated sensor observations.

## 🛠️ Tech Stack
- C++17
- CMake (if included in the archive)
- STL data structures and linear algebra basics

## 📦 Project Archive
The full source code is provided in `cpp-slam-simulator.zip` in this repository. Download and unzip it to explore or run the project.

## 🚀 Getting Started

### Prerequisites
- C++17 compiler (GCC or Clang)
- CMake 3.5 or newer (if the archive includes `CMakeLists.txt`)
- Any additional dependencies listed in `CMakeLists.txt` (for example Eigen, if used)

### 1. Unzip the project
```bash
unzip cpp-slam-simulator.zip
cd cpp-slam-simulator
```
If the extracted folder has a different name, `cd` into that folder.

### 2. Build with CMake
```bash
cmake -S . -B build
cmake --build build -j
```
If there is no `CMakeLists.txt`, compile the sources directly, for example:

```bash
g++ -std=c++17 -O2 -o slam-simulator src/*.cpp
```
Adjust the source paths to match the archive layout.

### 3. Run tests (if included)
```bash
ctest --test-dir build
```

### 4. Run the simulator
```bash
./build/cpp-slam-simulator
```
If the executable has a different name, run the binary produced in the `build` folder (or `./slam-simulator` if you compiled it directly). This is a console simulation, so it does not open a network port; check the source or config files in the archive for simulation parameters such as map size, noise levels, and trajectory settings.

## 🧭 About SLAM
SLAM lets an autonomous system build a map of an unknown environment while simultaneously estimating its own position within that map, fusing motion inputs with sensor observations to correct for drift over time.

## 👤 Author
**Keshav Sharma** — Software Engineer
- GitHub: https://github.com/Keshav2136
- Portfolio: https://developer.fluxiondynamic.com
- LinkedIn: https://www.linkedin.com/in/keshav2136
