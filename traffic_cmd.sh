#!/bin/bash
# traffic_cmd.sh - CLI wrapper for SALL Node Web Bridge API
# Usage: traffic_cmd.sh <command> [args...]

set -euo pipefail

BASE_URL="http://127.0.0.1:8000"
TIMEOUT=5

usage() {
    cat <<EOF
Usage: traffic_cmd.sh <command> [args...]

Commands:
  auto                    Set mode to AUTO
  manual                  Set mode to MANUAL
  set <stream> <color>    Set stream color (color: RED|YELLOW|GREEN|OFF)
  all <color>             Set all streams to color
  blink <on|off> [streams...] [interval_ms]  Toggle blink mode
  emergency               Emergency all-red (enters PREEMPTION)
  preempt <streams...> [duration_s]  Preempt streams (e.g., "0 1" 30)
  resync                  Hardware resync (RESYNC + INIT)
  test [on|off] [step_ms] Test lamps sequence (MANUAL mode only)
  status                  Get system status
  logs [limit]            Get activity logs
  config                  Get current config
  help                    Show this help

Examples:
  traffic_cmd.sh auto
  traffic_cmd.sh manual
  traffic_cmd.sh set 0 GREEN
  traffic_cmd.sh all RED
  traffic_cmd.sh blink on 0 1 500
  traffic_cmd.sh blink off
  traffic_cmd.sh emergency
  traffic_cmd.sh preempt 0 1 30
  traffic_cmd.sh resync
  traffic_cmd.sh test on 500
  traffic_cmd.sh status
EOF
}

api_call() {
    local method="$1"
    local endpoint="$2"
    local data="${3:-}"
    
    if [ -n "$data" ]; then
        curl -s -X "$method" "$BASE_URL$endpoint" \
            -H "Content-Type: application/json" \
            -d "$data" \
            --max-time "$TIMEOUT" || return 1
    else
        curl -s -X "$method" "$BASE_URL$endpoint" \
            --max-time "$TIMEOUT" || return 1
    fi
}

check_response() {
    local response="$1"
    local ok
    ok=$(echo "$response" | python3 -c "import sys, json; d=json.load(sys.stdin); print(d.get('ok', False))" 2>/dev/null || echo "false")
    if [ "$ok" = "True" ] || [ "$ok" = "true" ]; then
        echo "$response" | python3 -c "import sys, json; d=json.load(sys.stdin); print(d.get('message', 'OK'))" 2>/dev/null
        return 0
    else
        echo "$response" | python3 -c "import sys, json; d=json.load(sys.stdin); print('Error:', d.get('message', 'Unknown error'))" 2>/dev/null
        return 1
    fi
}

cmd_auto() {
    local resp
    resp=$(api_call POST "/api/mode" '{"mode": "AUTO"}')
    check_response "$resp"
}

cmd_manual() {
    local resp
    resp=$(api_call POST "/api/mode" '{"mode": "MANUAL"}')
    check_response "$resp"
}

cmd_set() {
    local stream="$1"
    local color="$2"
    if [[ ! "$stream" =~ ^[0-7]$ ]]; then
        echo "Error: stream must be 0-7"
        return 1
    fi
    color=$(echo "$color" | tr '[:lower:]' '[:upper:]')
    if [[ ! "$color" =~ ^(RED|YELLOW|GREEN|OFF)$ ]]; then
        echo "Error: color must be RED, YELLOW, GREEN, or OFF"
        return 1
    fi
    local resp
    resp=$(api_call POST "/api/manual/set" "{\"stream\": $stream, \"color\": \"$color\"}")
    check_response "$resp"
}

cmd_all() {
    local color="$1"
    color=$(echo "$color" | tr '[:lower:]' '[:upper:]')
    if [[ ! "$color" =~ ^(RED|YELLOW|GREEN|OFF)$ ]]; then
        echo "Error: color must be RED, YELLOW, GREEN, or OFF"
        return 1
    fi
    local resp
    resp=$(api_call POST "/api/manual/all" "{\"color\": \"$color\"}")
    check_response "$resp"
}

cmd_blink() {
    local enabled="$1"
    shift
    local streams=("$@")
    local interval_ms=500
    
    if [[ "$enabled" != "on" && "$enabled" != "off" ]]; then
        echo "Error: blink requires 'on' or 'off' as first argument"
        return 1
    fi
    
    if [ "$enabled" = "on" ]; then
        if [ ${#streams[@]} -eq 0 ]; then
            echo "Error: blink on requires at least one stream"
            return 1
        fi
        # Check if last arg is interval_ms
        if [ ${#streams[@]} -gt 0 ] && [[ "${streams[-1]}" =~ ^[0-9]+$ ]]; then
            interval_ms="${streams[-1]}"
            unset 'streams[-1]'
        fi
        # Validate streams
        for s in "${streams[@]}"; do
            if [[ ! "$s" =~ ^[0-7]$ ]]; then
                echo "Error: invalid stream $s (must be 0-7)"
                return 1
            fi
        done
        local streams_json
        streams_json=$(printf '"%s",' "${streams[@]}" | sed 's/,$//')
        local resp
        resp=$(api_call POST "/api/manual/blink" "{\"enabled\": true, \"streams\": [$streams_json], \"interval_ms\": $interval_ms}")
        check_response "$resp"
    else
        local resp
        resp=$(api_call POST "/api/manual/blink" '{"enabled": false, "streams": [], "interval_ms": 500}')
        check_response "$resp"
    fi
}

cmd_emergency() {
    local resp
    resp=$(api_call POST "/api/emergency" '{}')
    check_response "$resp"
}

cmd_preempt() {
    if [ $# -eq 0 ]; then
        echo "Error: preempt requires at least one stream"
        return 1
    fi
    local streams=("$@")
    local duration_sec=""
    
    # Check if last arg is duration
    if [ ${#streams[@]} -gt 0 ] && [[ "${streams[-1]}" =~ ^[0-9]+$ ]]; then
        duration_sec="${streams[-1]}"
        unset 'streams[-1]'
    fi
    
    # Validate streams
    for s in "${streams[@]}"; do
        if [[ ! "$s" =~ ^[0-7]$ ]]; then
            echo "Error: invalid stream $s (must be 0-7)"
            return 1
        fi
    done
    
    local streams_json
    streams_json=$(printf '"%s",' "${streams[@]}" | sed 's/,$//')
    local payload="{\"streams\": [$streams_json]"
    if [ -n "$duration_sec" ]; then
        payload="$payload, \"duration_sec\": $duration_sec"
    fi
    payload="$payload}"
    
    local resp
    resp=$(api_call POST "/api/preempt" "$payload")
    check_response "$resp"
}

cmd_resync() {
    local resp
    resp=$(api_call POST "/api/hw/resync" '{}')
    check_response "$resp"
}

cmd_test() {
    local enabled="on"
    local step_ms=500
    
    if [ $# -gt 0 ]; then
        if [[ "$1" =~ ^(on|off)$ ]]; then
            enabled="$1"
            shift
        fi
    fi
    if [ $# -gt 0 ] && [[ "$1" =~ ^[0-9]+$ ]]; then
        step_ms="$1"
    fi
    
    local resp
    resp=$(api_call POST "/api/hw/test" "{\"enabled\": $([ "$enabled" = "on" ] && echo true || echo false), \"step_ms\": $step_ms}")
    check_response "$resp"
}

cmd_status() {
    local resp
    resp=$(api_call GET "/api/status")
    echo "$resp" | python3 -c "import sys, json; d=json.load(sys.stdin); print(json.dumps(d.get('data', {}), indent=2))" 2>/dev/null || echo "$resp"
}

cmd_logs() {
    local limit=20
    if [ $# -gt 0 ] && [[ "$1" =~ ^[0-9]+$ ]]; then
        limit="$1"
    fi
    local resp
    resp=$(api_call GET "/api/logs?limit=$limit")
    echo "$resp" | python3 -c "import sys, json; d=json.load(sys.stdin); print(json.dumps(d.get('data', {}), indent=2))" 2>/dev/null || echo "$resp"
}

cmd_config() {
    local resp
    resp=$(api_call GET "/api/config")
    echo "$resp" | python3 -c "import sys, json; d=json.load(sys.stdin); print(json.dumps(d, indent=2))" 2>/dev/null || echo "$resp"
}

main() {
    if [ $# -eq 0 ]; then
        usage
        exit 1
    fi
    
    local cmd="$1"
    shift
    
    case "$cmd" in
        auto)       cmd_auto "$@" ;;
        manual)     cmd_manual "$@" ;;
        set)        cmd_set "$@" ;;
        all)        cmd_all "$@" ;;
        blink)      cmd_blink "$@" ;;
        emergency)  cmd_emergency "$@" ;;
        preempt)    cmd_preempt "$@" ;;
        resync)     cmd_resync "$@" ;;
        test)       cmd_test "$@" ;;
        status)     cmd_status "$@" ;;
        logs)       cmd_logs "$@" ;;
        config)     cmd_config "$@" ;;
        help|--help|-h) usage ;;
        *) echo "Error: Unknown command '$cmd'"; usage; exit 1 ;;
    esac
}

main "$@"