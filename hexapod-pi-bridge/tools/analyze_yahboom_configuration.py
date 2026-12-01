#!/usr/bin/env python3
"""Audit an explicit Yahboom configuration trial; never access the device."""
from analyze_yahboom_rate_trial import main

if __name__ == "__main__":
    main(configuration=True)
