# Repository Guidelines

## Project Structure

Use clear locations for scenario definitions, sensor simulation, position estimation, visualization, and tests. Follow the chosen stack’s directory conventions.

## Build, Test, and Run

Document its prerequisites, setup, launch, and test commands in a root `README.md`. Include a default scenario and explain how to change tunnel length, driving behavior, or sensor settings for a live walkthrough.

## Coding Style

Follow the chosen language’s standard indentation, naming, and formatting conventions. Use descriptive names and make units explicit at model boundaries, such as `tunnel_length_m` and `speed_mps`. Keep scenario settings easy to find and record assumptions about vehicle motion, sensor noise, and GPS availability.

## Testing and Evaluation

Use reproducible scenarios with single-lane tunnels from 500 m to 5 km. Exercise tunnel entry, GNSS outage, an in-tunnel exit, and signal recovery. Compare estimated and true positions over time, report position error and exit timing, and explain the conditions that cause failures. Record scenario parameters and any random seeds needed to reproduce the results.

## Changes and Pull Requests

Use short commit subjects that describe the change. In pull requests, explain changes to the model or scenarios and summarize the checks run. Include a screenshot when the simulator view changes. Update the evaluation report and generated results when the model or benchmarks change.
