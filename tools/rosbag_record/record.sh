#!/usr/bin/env bash
set -euo pipefail

usage() {
    cat <<'USAGE'
Usage:
  record.sh --output NEW_DIR --topics TOPIC [TOPIC ...] [--qos-overrides FILE]
  record.sh --output NEW_DIR --profile NAME_OR_FILE [--qos-overrides FILE]

Records live ROS 2 topics to MCAP. Use absolute topic names.
A bundled profile name resolves to profiles/NAME.txt.
Profile files list one topic per line and allow blank lines and # comments.
Stop with Ctrl-C to finalize the bag.
USAGE
}

fail() {
    printf 'record.sh: %s\n' "$*" >&2
    exit 2
}

output=
profile=
qos=
topics=()
selection=
while (( $# )); do
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
        --output|--profile|--qos-overrides)
            [[ ${2:-} && $2 != --* ]] || fail "$1 requires a value"
            case "$1" in
                --output) output=$2 ;;
                --profile)
                    [[ ! $selection ]] || fail 'select topics once with --topics or --profile'
                    selection=profile
                    profile=$2
                    ;;
                --qos-overrides) qos=$2 ;;
            esac
            shift 2
            ;;
        --topics)
            [[ ! $selection ]] || fail 'select topics once with --topics or --profile'
            selection=topics
            shift
            while (( $# )) && [[ $1 != -* ]]; do
                topics+=("$1")
                shift
            done
            (( ${#topics[@]} )) || fail '--topics requires at least one topic'
            ;;
        *) fail "unknown argument: $1 (see --help)" ;;
    esac
done

[[ $output ]] || fail '--output is required (see --help)'
[[ $selection ]] || fail '--topics or --profile is required (see --help)'
[[ ! -e $output && ! -L $output ]] || fail "output path already exists: $output"

if [[ $selection == profile ]]; then
    if [[ $profile =~ ^[a-zA-Z0-9_-]+$ ]]; then
        script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
        profile="$script_dir/profiles/$profile.txt"
    fi
    [[ -f $profile && -r $profile ]] || fail "topic profile is missing or unreadable: $profile"
    while IFS=$' \t\r' read -r topic extra || [[ $topic || $extra ]]; do
        [[ $topic && $topic != \#* ]] || continue
        [[ ! $extra || $extra == \#* ]] || fail "expected one topic per line in $profile: $topic $extra"
        topics+=("$topic")
    done < "$profile"
fi
(( ${#topics[@]} )) || fail 'empty topic selection'
for topic in "${topics[@]}"; do
    [[ $topic =~ ^(/[a-zA-Z_][a-zA-Z0-9_]*)+$ ]] || fail "invalid absolute topic name: $topic"
done

options=(-s mcap -o "$output")
if [[ $qos ]]; then
    [[ -f $qos && -r $qos ]] || fail "QoS override file is missing or unreadable: $qos"
    options+=(--qos-profile-overrides-path "$qos")
fi
command -v ros2 >/dev/null 2>&1 || fail 'ros2 CLI not found. Source your ROS 2 setup.bash first.'
exec ros2 bag record "${options[@]}" --topics "${topics[@]}"
