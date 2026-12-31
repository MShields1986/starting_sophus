#!/bin/bash

jobs=$(( ($(nproc) + 1) / 2 ))

cmake -S . -B build/ && cmake --build build/ --parallel "$jobs"
