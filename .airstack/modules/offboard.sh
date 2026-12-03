#!/usr/bin/env bash

function cmd_offboard_dispatch {
    local sub="${1:-help}"
    if [ "$#" -gt 0 ]; then shift; fi
    case "$sub" in
        plan|run)
            if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
                print_command_help offboard-compute
                return
            fi
            if [[ "${1:-}" != "--fleet" || -z "${2:-}" ]]; then
                print_command_help offboard-compute >&2
                return 1
            fi
            _require_python_yaml "'airstack offboard-compute' commands" || return 1
            local fleet_file
            fleet_file="$(_fleet_file_of "$2")"
            shift 2
            python3 "$PROJECT_ROOT/tools/fleet/plan_offboard.py" \
                "$sub" "$fleet_file" --project-root "$PROJECT_ROOT" "$@"
            ;;
        help|-h|--help) print_command_help offboard-compute ;;
        *)
            log_error "Unknown offboard-compute subcommand: '$sub'"
            print_command_help offboard-compute
            return 1
            ;;
    esac
}

function register_offboard_commands {
    COMMANDS["offboard-compute"]="cmd_offboard_dispatch"
    COMMAND_HELP["offboard-compute"]="Plan and run standalone API workers for a fleet"
}
