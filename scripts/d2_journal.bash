# Source from the interactive user's .bashrc; never used by the robot service.
_D2_JOURNAL_VIEWER="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/d2_journal_view.py"

journalctl() {
    local _d2_unit=''
    if [[ $# -eq 3 ]]; then
        if [[ ( $1 == -u || $1 == --unit ) && ( $3 == -f || $3 == --follow ) ]]; then
            _d2_unit=$2
        elif [[ ( $1 == -f || $1 == --follow ) && ( $2 == -u || $2 == --unit ) ]]; then
            _d2_unit=$3
        fi
    fi
    if [[ -t 1 && ${TERM:-dumb} != dumb && -r $_D2_JOURNAL_VIEWER &&
          ( $_d2_unit == d2-select-launcher.service || $_d2_unit == d2-select-launcher ) ]]; then
        python3 -B "$_D2_JOURNAL_VIEWER" "$@"
    else
        command journalctl "$@"
    fi
}
