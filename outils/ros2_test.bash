# Commandes de test du workspace ROS 2.
# A charger dans le conteneur :   source /ws/src/outils/ros2_test.bash
#
#   ros2_test                   compile puis teste TOUS les paquets du workspace
#   ros2_test_only <paquet>     compile puis teste un seul paquet
#
# Le workspace est /ws par défaut (comme dans la fiche) ; sinon : export ROS2_WS=/chemin

_ros2_ws() { echo "${ROS2_WS:-/ws}"; }

_ros2_env() {
    if [ -z "$ROS_DISTRO" ]; then
        source /opt/ros/jazzy/setup.bash || return 1
    fi
    # Domaine ROS à part : les tests ne parlent pas aux nœuds déjà lancés (RViz, simu...)
    export ROS_DOMAIN_ID="${ROS2_TEST_DOMAIN_ID:-77}"
}

ros2_test() {
    (
        _ros2_env || exit 1
        cd "$(_ros2_ws)" || exit 1
        echo "== Compilation de tous les paquets"
        colcon build --symlink-install || exit 1
        source install/setup.bash
        echo "== Tests de tous les paquets"
        colcon test --event-handlers console_cohesion+
        echo "== Résultat"
        colcon test-result --verbose
    )
}

ros2_test_only() {
    if [ -z "$1" ]; then
        echo "Usage : ros2_test_only <nom_du_paquet>"
        return 2
    fi
    (
        _ros2_env || exit 1
        cd "$(_ros2_ws)" || exit 1
        if ! colcon list --names-only | grep -qx "$1"; then
            echo "Paquet '$1' introuvable. Paquets du workspace :"
            colcon list --names-only | sed 's/^/  - /'
            exit 2
        fi
        echo "== Compilation de $1 (et de ses dépendances)"
        colcon build --symlink-install --packages-up-to "$1" || exit 1
        source install/setup.bash
        echo "== Tests de $1"
        colcon test --packages-select "$1" --event-handlers console_cohesion+
        echo "== Résultat"
        colcon test-result --test-result-base "build/$1" --verbose
    )
}

# Complétion avec la touche Tab : ros2_test_only mon_<Tab>
_ros2_test_only_complete() {
    local paquets
    paquets=$(cd "$(_ros2_ws)" 2>/dev/null && colcon list --names-only 2>/dev/null)
    COMPREPLY=($(compgen -W "$paquets" -- "${COMP_WORDS[COMP_CWORD]}"))
}
complete -F _ros2_test_only_complete ros2_test_only
