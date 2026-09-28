# LinuxCNC Measurement Runner

A comprehensive measurement system for LinuxCNC that supports multiple movement patterns, configurable parameters, and automated data logging.

## Features

- **Multiple Movement Patterns**: Zigzag, Circle, Square, and Random patterns
- **Fixed Z-axis Movement**: Robot moves only in X and Y planes with configurable fixed Z position
- **G-code Generation**: Uses proper G-code instead of MDI commands for smooth interpolated movements
- **Configurable Margins**: Set safety margins for all sides of the work area
- **Periodic Stops**: Optional stops during movement for measurement stability
- **Automatic Data Logging**: CSV output with timestamps and position data
- **Command-line Interface**: Easy-to-use CLI with extensive configuration options

## Quick Start

### Basic Usage

```bash
# Run a simple zigzag pattern
python measurement_cli.py zigzag

# Run a circular pattern with 5 concentric circles
python measurement_cli.py circle --num-circles 5

# Run a square pattern with periodic stops
python measurement_cli.py square --enable-stops --points-before-stop 5
```

### Preview G-code (Dry Run)

```bash
# Preview the G-code without running
python measurement_cli.py zigzag --dry-run

# Save G-code to file
python measurement_cli.py circle --save-gcode my_pattern.ngc
```

## Movement Patterns

### 1. Zigzag Pattern
Creates a back-and-forth scanning pattern across the work area.

```bash
python measurement_cli.py zigzag --num-passes 12
```

Parameters:
- `--num-passes`: Number of horizontal passes (default: 10)

### 2. Circle Pattern
Creates smooth concentric circular movements using G02/G03 circular interpolation.

```bash
python measurement_cli.py circle --num-circles 3
python measurement_cli.py circle --counter-clockwise --num-circles 2
```

Parameters:
- `--num-circles`: Number of concentric circles (default: 1)
- `--counter-clockwise`: Generate counter-clockwise circles (default: clockwise)
- `--num-points`: Used only for preview visualization (default: 36)

**Note**: This pattern uses native G-code circular interpolation (G02/G03) for perfectly smooth motion without the acceleration/deceleration issues of linear segments.

### 3. Square Pattern
Creates concentric square patterns.

```bash
python measurement_cli.py square --num-squares 5
```

Parameters:
- `--num-squares`: Number of concentric squares (default: 3)

### 4. Random Pattern
Creates random point movements within the work area.

```bash
python measurement_cli.py random --num-points 100 --random-seed 42
```

Parameters:
- `--num-points`: Number of random points (default: 50)
- `--random-seed`: Seed for reproducible patterns (optional)

## Configuration Options

### Work Area and Margins

```bash
# Set all margins to the same value (convenient for uniform margins)
python measurement_cli.py zigzag --margin 100

# Set custom work area and individual margins
python measurement_cli.py zigzag \
    --x-min 0 --x-max 5300 \
    --y-min 0 --y-max 5200 \
    --margin-left 150 --margin-right 100 \
    --margin-top 100 --margin-bottom 100

# Combine general and specific margins (specific ones override general)
python measurement_cli.py circle --margin 75 --margin-left 150
```

### Movement Parameters

```bash
# Set Z position and feed rate
python measurement_cli.py circle \
    --z-position -50 \
    --feed-rate 6000
```

### Periodic Stops

```bash
# Enable stops every 8 points for 1.5 seconds
python measurement_cli.py zigzag \
    --enable-stops \
    --points-before-stop 8 \
    --stop-duration 1.5
```

### Output Control

```bash
# Specify custom output file
python measurement_cli.py square --output-file my_measurement.csv

# Save G-code file alongside CSV data
python measurement_cli.py zigzag --save-gcode my_zigzag_pattern.ngc

# Default filename formats:
# CSV: <pattern>_<timestamp>.csv (e.g., zigzag_20241201_143022.csv)
# G-code: <pattern>_<timestamp>.ngc (e.g., zigzag_20241201_143022.ngc)
```

### Interactive Mode

```bash
# Load G-code in LinuxCNC and wait for user confirmation
python measurement_cli.py circle --wait-for-user

# This will:
# 1. Generate and load the G-code into LinuxCNC
# 2. Display the toolpath in the GUI
# 3. Wait for you to press ENTER before starting
# 4. Automatically save the G-code file for reference
```

## Configuration Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `--x-min` | 0 | Minimum X coordinate |
| `--x-max` | 5300 | Maximum X coordinate |
| `--y-min` | 0 | Minimum Y coordinate |
| `--y-max` | 5200 | Maximum Y coordinate |
| `--margin` | - | Set all margins to same value |
| `--margin-left` | 50 | Left margin |
| `--margin-right` | 50 | Right margin |
| `--margin-top` | 50 | Top margin |
| `--margin-bottom` | 50 | Bottom margin |
| `--z-position` | 0 | Fixed Z position |
| `--feed-rate` | 8000 | Feed rate |
| `--enable-stops` | False | Enable periodic stops |
| `--points-before-stop` | 10 | Points before each stop |
| `--stop-duration` | 1.0 | Stop duration (seconds) |
| `--output-file` | auto | Output CSV filename |
| `--save-gcode` | auto | Save G-code filename |
| `--wait-for-user` | False | Wait for user input before running |

## Output Data

### CSV Data Logging

The system automatically logs position data to a CSV file with the following columns:

- `time`: Unix timestamp
- `x`: X coordinate
- `y`: Y coordinate  
- `z`: Z coordinate

Example output:
```csv
time,x,y,z
1701435022.123,150.000,150.000,-50.000
1701435022.223,200.000,150.000,-50.000
1701435022.323,250.000,150.000,-50.000
```

### G-code Header Comments

All generated G-code files include informative header comments showing:

- Generation timestamp
- Exact command used to create the pattern
- Pattern type and point count
- Effective work area dimensions

Example G-code header:
```gcode
%
(Generated by LinuxCNC Measurement Runner)
(Date: 2024-12-01 14:30:22)
(Command: python measurement_cli.py circle --num-circles 3 --margin 100 --feed-rate 5000)
(Pattern: circle, Points: 111)
(Work area: X100.0-5200.0 Y100.0-5100.0 Z-25)
()
G21
G90
G1 F5000
...
```

This makes it easy to reproduce measurements or understand how a G-code file was generated.

## Safety Features

- **Margin validation**: Ensures effective work area is valid after applying margins
- **Parameter validation**: Validates all configuration parameters before execution
- **LinuxCNC state checking**: Verifies system is homed and ready before starting
- **Graceful interruption**: Handles Ctrl+C interruption safely

## Requirements

- LinuxCNC with Python interface
- Python 3.7+
- Machine must be homed and in idle state

## Advanced Usage

### Custom Patterns via Python API

```python
from run_measurement import MeasurementConfig, MeasurementRunner, create_movement_pattern

# Create configuration
config = MeasurementConfig(
    margin_left=100,
    margin_right=100,
    z_position=-25,
    feed_rate=5000,
    enable_stops=True,
    points_before_stop=10,
    stop_duration=0.5
)

# Create and run pattern
runner = MeasurementRunner(config)
pattern = create_movement_pattern('zigzag', config, num_passes=15)
runner.run_measurement(pattern)
```

### Extending with Custom Patterns

You can create custom movement patterns by extending the `MovementPattern` class:

```python
class SpiralMovement(MovementPattern):
    def generate_points(self) -> List[Coordinate]:
        # Implement your custom pattern logic here
        points = []
        # ... generate spiral points ...
        return points
```

## GUI Visualization

The system now automatically detects and integrates with the LinuxCNC Axis GUI for optimal toolpath visualization:

### Axis GUI Integration

1. **Automatic Detection**: System checks if Axis GUI is running using `axis-remote --ping`
2. **Enhanced Visualization**: Uses `axis-remote` command to load G-code files directly into Axis
3. **Fallback Support**: Works with other LinuxCNC GUIs using standard program loading
4. **Clear Status Messages**: Reports whether Axis GUI was detected and toolpath loaded

### Key Features for GUI Integration

1. **Automatic Toolpath Display**: G-code files are loaded for complete toolpath visualization
2. **Interactive Mode**: Use `--wait-for-user` to inspect the toolpath before running
3. **Persistent G-code Files**: Files are saved permanently when using `--save-gcode` or `--wait-for-user`
4. **Axis-Specific Loading**: Direct integration with Axis GUI for reliable visualization

### Status Messages

The system provides clear feedback about GUI integration:

```
Axis GUI detected - toolpath visualization will be available
Toolpath loaded in Axis GUI for visualization
```

Or if Axis is not available:

```
Axis GUI not detected - using standard LinuxCNC program loading
```

## Troubleshooting

### Common Issues

1. **"LinuxCNC not ready"**: Ensure LinuxCNC is running and the machine is homed
2. **"Effective range is invalid"**: Check that margins don't exceed work area
3. **Import errors**: Ensure LinuxCNC Python interface is available
4. **Toolpath not visible in Axis**: 
   - Check that Axis GUI is running (not just LinuxCNC)
   - Look for "Axis GUI detected" message at startup
   - Try using `--wait-for-user` mode to verify visualization
5. **"axis-remote" command not found**: Install LinuxCNC Axis package

### Debug Mode

Use `--dry-run` to preview the generated G-code without running:

```bash
python measurement_cli.py zigzag --dry-run
```

This shows the G-code preview and movement statistics without executing the program.

### Interactive Testing

For the best experience when setting up new patterns:

```bash
# Load pattern and inspect visually before running
python measurement_cli.py zigzag --wait-for-user --save-gcode test_pattern.ngc
``` 