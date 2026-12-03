#!/usr/bin/env bash

function cmd_fleet_api_dispatch {
    local sub="${1:-help}"
    if [ "$#" -gt 0 ]; then shift; fi
    case "$sub" in
        plan|run)
            if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
                print_command_help fleet-api
                return
            fi
            if [[ "${1:-}" != "--fleet" || -z "${2:-}" ]]; then
                print_command_help fleet-api >&2
                return 1
            fi
            _require_python_yaml "'airstack fleet-api' commands" || return 1
            local fleet_file
            fleet_file="$(_fleet_file_of "$2")"
            shift 2
            python3 "$PROJECT_ROOT/tools/fleet/plan_fleet_api.py" \
                "$sub" "$fleet_file" --project-root "$PROJECT_ROOT" "$@"
            ;;
        help|-h|--help) print_command_help fleet-api ;;
        *)
            log_error "Unknown fleet-api subcommand: '$sub'"
            print_command_help fleet-api
            return 1
            ;;
    esac
}

function register_fleet_api_commands {
    COMMANDS["fleet-api"]="cmd_fleet_api_dispatch"
    COMMAND_HELP["fleet-api"]="Plan and run standalone API workers for a fleet"
}
