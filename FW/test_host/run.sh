#!/bin/sh
# エンジンの自動テスト(PC, g++)
cd "$(dirname "$0")" && g++ -O2 -std=gnu++17 -Wall -Wextra test_core.cpp ../src/acq.cpp ../src/scope_math.cpp -o /tmp/tc && /tmp/tc
