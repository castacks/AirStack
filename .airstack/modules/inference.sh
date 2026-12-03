#!/usr/bin/env bash

# Used by fleet up/down. The fleet's host labels match the local short hostname
# unless AIRSTACK_INFERENCE_HOST explicitly selects a different label.
function _run_fleet_inference {
    local fleet_file="$1"; shift
    local opts=()
    [[ "${AIRSTACK_DRY_RUN:-}" == "1" ]] && opts+=(--dry-run)
    _require_python_yaml "'airstack inference' commands" || return 1
    python3 "$PROJECT_ROOT/tools/fleet/plan_inference.py" local "$fleet_file" \
        --project-root "$PROJECT_ROOT" "${opts[@]}" -- "$@"
}

function _start_fleet_inference {
    local fleet_file="$1"; shift
    local opts=(up -d --wait)
    if [[ "${AIRSTACK_NO_IMAGE_BUILD:-}" == "1" ]]; then
        opts+=(--no-build)
    else
        local arg
        for arg in "$@"; do
            case "$arg" in --build|--no-build) opts+=("$arg");; esac
        done
    fi
    _run_fleet_inference "$fleet_file" "${opts[@]}"
}

function cmd_inference_dispatch {
    local sub="${1:-help}"
    if [ "$#" -gt 0 ]; then shift; fi
    case "$sub" in
        plan|run)
            if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
                print_command_help inference
                return
            fi
            if [[ "${1:-}" != "--fleet" || -z "${2:-}" ]]; then
                print_command_help inference >&2
                return 1
            fi
            _require_python_yaml "'airstack inference' commands" || return 1
            local fleet_file
            fleet_file="$(_fleet_file_of "$2")"
            shift 2
            python3 "$PROJECT_ROOT/tools/fleet/plan_inference.py" \
                "$sub" "$fleet_file" --project-root "$PROJECT_ROOT" "$@"
            ;;
        help|-h|--help) print_command_help inference ;;
        *)
            log_error "Unknown inference subcommand: '$sub'"
            print_command_help inference
            return 1
            ;;
    esac
}

function register_inference_commands {
    COMMANDS["inference"]="cmd_inference_dispatch"
    COMMAND_HELP["inference"]="Plan and run standalone inference servers for a fleet"
}
