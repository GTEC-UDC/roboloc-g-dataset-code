#!/usr/bin/env python3
"""
Command-line interface for LinuxCNC Measurement Runner
"""

import argparse
import sys
from run_measurement import MeasurementConfig, MeasurementRunner, create_movement_pattern


def create_parser():
    """Create command-line argument parser."""
    parser = argparse.ArgumentParser(
        description="Run automated measurements with LinuxCNC",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  # Run a zigzag pattern with 10 passes
  python measurement_cli.py zigzag --num-passes 10

  # Run a smooth circular pattern with 3 concentric circles
  python measurement_cli.py circle --num-circles 3

  # Load G-code in LinuxCNC and wait for user confirmation before running
  python measurement_cli.py square --wait-for-user

  # Save G-code file and run measurement  
  python measurement_cli.py zigzag --save-gcode my_zigzag.ngc

  # Set all margins to 100 and use custom feed rate
  python measurement_cli.py square --margin 100 --feed-rate 6000

  # Preview G-code without running
  python measurement_cli.py circle --dry-run --export-gcode preview.ngc
        """
    )
    
    # Movement pattern
    parser.add_argument(
        'pattern',
        choices=['zigzag', 'circle', 'square', 'random'],
        help='Movement pattern to execute'
    )
    
    # Machine limits
    parser.add_argument('--x-min', type=float, default=0, help='Minimum X coordinate (default: 0)')
    parser.add_argument('--x-max', type=float, default=5300, help='Maximum X coordinate (default: 5300)')
    parser.add_argument('--y-min', type=float, default=0, help='Minimum Y coordinate (default: 0)')
    parser.add_argument('--y-max', type=float, default=5200, help='Maximum Y coordinate (default: 5200)')
    
    # Margins
    parser.add_argument('--margin', type=float, help='Set all margins to the same value (overridden by individual margin settings)')
    parser.add_argument('--margin-left', type=float, help='Left margin (default: 50, or --margin value)')
    parser.add_argument('--margin-right', type=float, help='Right margin (default: 50, or --margin value)')
    parser.add_argument('--margin-top', type=float, help='Top margin (default: 50, or --margin value)')
    parser.add_argument('--margin-bottom', type=float, help='Bottom margin (default: 50, or --margin value)')
    
    # Z position and feed rate
    parser.add_argument('--z-position', type=float, default=0, help='Fixed Z position (default: 0)')
    parser.add_argument('--feed-rate', type=float, default=8000, help='Feed rate (default: 8000)')
    
    # Periodic stops
    parser.add_argument('--enable-stops', action='store_true', help='Enable periodic stops')
    parser.add_argument('--points-before-stop', type=int, default=10, help='Points before each stop (default: 10)')
    parser.add_argument('--stop-duration', type=float, default=1.0, help='Stop duration in seconds (default: 1.0)')
    
    # Output
    parser.add_argument('--output-file', type=str, help='Output CSV file (default: auto-generated)')
    parser.add_argument('--save-gcode', type=str, help='Save G-code to file (default: auto-generated if --wait-for-user)')
    parser.add_argument('--wait-for-user', action='store_true', help='Load G-code in LinuxCNC and wait for user to press ENTER before running')
    
    # Pattern-specific parameters
    pattern_group = parser.add_argument_group('pattern-specific parameters')
    
    # Zigzag parameters
    pattern_group.add_argument('--num-passes', type=int, default=10, help='Number of passes for zigzag (default: 10)')
    
    # Circle parameters
    pattern_group.add_argument('--num-points', type=int, default=36, help='Number of points for circle/random (default: 36 for circle, 50 for random)')
    pattern_group.add_argument('--num-circles', type=int, default=1, help='Number of concentric circles (default: 1)')
    pattern_group.add_argument('--counter-clockwise', action='store_true', help='Generate counter-clockwise circles (default: clockwise)')
    
    # Square parameters
    pattern_group.add_argument('--num-squares', type=int, default=3, help='Number of concentric squares (default: 3)')
    
    # Random parameters
    pattern_group.add_argument('--random-seed', type=int, help='Random seed for reproducible random patterns')
    
    # Utility options
    parser.add_argument('--dry-run', action='store_true', help='Generate G-code without running')
    parser.add_argument('--export-gcode', type=str, help='Export G-code to file')
    
    return parser


def main():
    """Main CLI entry point."""
    parser = create_parser()
    args = parser.parse_args()
    
    # Handle margin settings (general margin can be overridden by specific margins)
    default_margin = args.margin if args.margin is not None else 50
    margin_left = args.margin_left if args.margin_left is not None else default_margin
    margin_right = args.margin_right if args.margin_right is not None else default_margin
    margin_top = args.margin_top if args.margin_top is not None else default_margin
    margin_bottom = args.margin_bottom if args.margin_bottom is not None else default_margin
    
    # Create configuration
    config = MeasurementConfig(
        x_min=args.x_min,
        x_max=args.x_max,
        y_min=args.y_min,
        y_max=args.y_max,
        margin_left=margin_left,
        margin_right=margin_right,
        margin_top=margin_top,
        margin_bottom=margin_bottom,
        z_position=args.z_position,
        feed_rate=args.feed_rate,
        enable_stops=args.enable_stops,
        points_before_stop=args.points_before_stop,
        stop_duration=args.stop_duration,
        output_file=args.output_file,
        save_gcode_file=args.save_gcode,
        wait_for_user=args.wait_for_user,
    )
    
    try:
        config.validate()
    except ValueError as e:
        print(f"Configuration error: {e}", file=sys.stderr)
        sys.exit(1)
    
    # Create movement pattern with pattern-specific parameters
    pattern_kwargs = {}
    
    if args.pattern == 'zigzag':
        pattern_kwargs['num_passes'] = args.num_passes
    elif args.pattern == 'circle':
        pattern_kwargs['num_points'] = args.num_points
        pattern_kwargs['num_circles'] = args.num_circles
        pattern_kwargs['clockwise'] = not args.counter_clockwise
    elif args.pattern == 'square':
        pattern_kwargs['num_squares'] = args.num_squares
    elif args.pattern == 'random':
        pattern_kwargs['num_points'] = args.num_points if args.num_points != 36 else 50  # Default for random
        if args.random_seed is not None:
            pattern_kwargs['seed'] = args.random_seed
    
    # Create command line string for documentation
    command_line = " ".join(sys.argv)
    
    try:
        pattern = create_movement_pattern(args.pattern, config, command_line=command_line, **pattern_kwargs)
    except ValueError as e:
        print(f"Pattern creation error: {e}", file=sys.stderr)
        sys.exit(1)
    
    # Handle dry-run or G-code exporting
    if args.dry_run or args.export_gcode:
        gcode = pattern.generate_gcode()
        
        if args.export_gcode:
            with open(args.export_gcode, 'w') as f:
                f.write(gcode)
            print(f"G-code exported to: {args.export_gcode}")
        
        if args.dry_run:
            print("Generated G-code preview:")
            print("-" * 50)
            lines = gcode.split('\n')
            # Show first 10 and last 10 lines for preview
            if len(lines) > 20:
                for line in lines[:10]:
                    print(line)
                print(f"... ({len(lines) - 20} more lines) ...")
                for line in lines[-10:]:
                    print(line)
            else:
                print(gcode)
            print("-" * 50)
            print(f"Total G-code lines: {len(lines)}")
            print(f"Movement points: {len(pattern.generate_points())}")
            return
    
    # Run the measurement
    try:
        runner = MeasurementRunner(config)
        print(f"Running {args.pattern} measurement pattern...", file=sys.stderr)
        print(f"Effective area: X({config.effective_x_min:.1f} to {config.effective_x_max:.1f}) "
              f"Y({config.effective_y_min:.1f} to {config.effective_y_max:.1f})", file=sys.stderr)
        
        runner.run_measurement(pattern)
        
    except Exception as e:
        print(f"Error: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main() 