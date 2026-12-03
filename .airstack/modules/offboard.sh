#!/usr/bin/env bash

function cmd_offboard_dispatch {
    local sub="${1:-help}"
    if [ "$#" -gt 0 ]; then shift; fi
    case "$sub" in
        plan)
            if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
                print_command_help offboard
                return
            fi
            if [[ "${1:-}" != "--fleet" || -z "${2:-}" ]]; then
                log_error "Usage: airstack offboard plan --fleet <name-or-path> [--output <new-dir>]"
                return 1
            fi
            _require_python_yaml "'airstack offboard' commands" || return 1
            local fleet_file
            fleet_file="$(_fleet_file_of "$2")"
            shift 2
            python3 "$PROJECT_ROOT/tools/fleet/plan_offboard.py" \
                "$fleet_file" --project-root "$PROJECT_ROOT" "$@"
            ;;
        help|-h|--help) print_command_help offboard ;;
        *)
            log_error "Unknown offboard subcommand: '$sub'"
            print_command_help offboard
            return 1
            ;;
    esac
}

function register_offboard_commands {
    COMMANDS["offboard"]="cmd_offboard_dispatch"
    COMMAND_HELP["offboard"]="Plan offboard API assignments and standalone Compose workers"
}
