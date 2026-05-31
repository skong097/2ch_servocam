# omx_reactor scripts — bash tab-completion
# 사용: ~/.bashrc 에 한 줄 추가
#   [ -f "$HOME/omx_reactor/scripts/completion.bash" ] && source "$HOME/omx_reactor/scripts/completion.bash"

# ---------- run_demo.sh ----------
_omx_run_demo() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    case "$cur" in
        --camera=*)
            COMPREPLY=( $(compgen -W "v4l2 file external gazebo" -- "${cur#*=}") )
            return ;;
        --robot=*)
            COMPREPLY=( $(compgen -W "sim real" -- "${cur#*=}") )
            return ;;
        --port=*)
            local devs
            devs=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null)
            COMPREPLY=( $(compgen -W "$devs" -- "${cur#*=}") )
            return ;;
        --video-device=*)
            local devs
            devs=$(ls /dev/video* 2>/dev/null)
            COMPREPLY=( $(compgen -W "$devs" -- "${cur#*=}") )
            return ;;
        --file-path=*)
            COMPREPLY=( $(compgen -f -- "${cur#*=}") )
            return ;;
    esac
    local opts="--camera= --video-device= --file-path= --robot= --port= --no-browser -h --help"
    COMPREPLY=( $(compgen -W "$opts" -- "$cur") )
    # `=` 로 끝나는 옵션 뒤에 공백 안 붙게
    [[ "${COMPREPLY[0]}" == *= ]] && compopt -o nospace 2>/dev/null
}
complete -F _omx_run_demo run_demo.sh ./run_demo.sh

# ---------- run_real.sh ----------
_omx_run_real() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    case "$cur" in
        --port=*)
            local devs
            devs=$(ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null)
            COMPREPLY=( $(compgen -W "$devs" -- "${cur#*=}") )
            return ;;
        --prefix=*)
            return ;;
    esac
    local opts="--port= --no-init-position --prefix= -h --help"
    COMPREPLY=( $(compgen -W "$opts" -- "$cur") )
    [[ "${COMPREPLY[0]}" == *= ]] && compopt -o nospace 2>/dev/null
}
complete -F _omx_run_real run_real.sh ./run_real.sh

# ---------- stop_demo.sh (no options) ----------
_omx_stop_demo() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    COMPREPLY=( $(compgen -W "-h --help" -- "$cur") )
}
complete -F _omx_stop_demo stop_demo.sh ./stop_demo.sh

# ---------- run_palm.sh (scout_reactor 단순 모드) ----------
_scout_run_palm() {
    local cur="${COMP_WORDS[COMP_CWORD]}"
    case "$cur" in
        --device=*)
            local devs
            devs=$(ls /dev/video* 2>/dev/null)
            COMPREPLY=( $(compgen -W "$devs" -- "${cur#*=}") )
            return ;;
        --pixel-format=*)
            COMPREPLY=( $(compgen -W "YUYV MJPG" -- "${cur#*=}") )
            return ;;
        --size=*|--cooldown=*|--min-conf=*)
            return ;;
    esac
    local opts="--device= --pixel-format= --size= --cooldown= --min-conf= -h --help"
    COMPREPLY=( $(compgen -W "$opts" -- "$cur") )
    [[ "${COMPREPLY[0]}" == *= ]] && compopt -o nospace 2>/dev/null
}
complete -F _scout_run_palm run_palm.sh ./run_palm.sh
