#!/bin/bash
timeout 40 ./scripts/install_pi.sh > /tmp/a 2>&1; echo "interrupted: $?"; tail -n 2 /tmp/a | cut -c1-200; ls ~/robot-ros ~/robot-ros/envs
./scripts/install_pi.sh > /tmp/b 2>&1; echo "again: $?"; tail -n 6 /tmp/b
./scripts/install_pi.sh > /tmp/c 2>&1; echo "once more: $?"; tail -n 6 /tmp/c; grep -c "converting it" /tmp/b /tmp/c; true
