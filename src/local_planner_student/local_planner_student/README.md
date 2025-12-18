# local_planner_student — guide de test rapide

## Pré-requis

1) Sourcing ROS :

```sh
. /opt/ros/$ROS_DISTRO/setup.sh
```

2) Dépendance Python pour les quaternions (tf_transformations) :

- Option A (recommandé) :
```sh
sudo apt-get update
sudo apt-get install ros-$ROS_DISTRO-tf-transformations
```


## Build du workspace

```sh
cd /home/sylvain/cpe_lyon/robotique-mobile/global-planner
colcon build --packages-select local_planner_student --symlink-install
. install/setup.sh
```

## Lancer le local planner

```sh
ros2 run local_planner_student local_planner
```

Dans un autre terminal (sourcé), lance le générateur de trajectoire de test :

```sh
ros2 run local_planner_student test_path_generator
```

## Appels de services — tests unitaires

- Envoyer un but simple (en odom) :
```sh
ros2 service call /goalService local_planner_srvs/srv/LocalGoal "{goal_pose2d: {x: 0.5, y: 0.0, theta: 0.0}}"
```

- Vérifier que des vitesses sont publiées :
```sh
ros2 topic echo /cmd_vel
```

- But latéral pour vérifier le gating angulaire (rotation avant translation) :
```sh
ros2 service call /goalService local_planner_srvs/srv/LocalGoal "{goal_pose2d: {x: 0.0, y: 0.5, theta: 0.0}}"
```

- Orientation finale (rotation à la fin) :
```sh
ros2 service call /goalService local_planner_srvs/srv/LocalGoal "{goal_pose2d: {x: 0.5, y: 0.0, theta: 1.57}}"
```

## Paramètres utiles (override à l’exécution)

- Réduire le seuil d’angle pour autoriser rapidement la translation :
```sh
ros2 run local_planner_student local_planner --ros-args -p ANGLE_TO_ALLOW_LINEAR:=0.05
```

- Forcer une détection d’obstacle (pour tester le blocage) :
```sh
ros2 run local_planner_student local_planner --ros-args -p OBSTACLE_RANGE:=10.0
```

- Limiter/saturer les vitesses :
```sh
ros2 run local_planner_student local_planner --ros-args -p K_LINEAR:=0.5 -p K_ANGULAR:=3.0 -p SAT_LINEAR:=0.3 -p SAT_ANGULAR:=1.0
```

## Vérifications rapides

- Odom disponible :
```sh
ros2 topic echo /odom --qos-reliability best_effort --qos-durability volatile
```

- Fréquence de publication :
```sh
ros2 topic hz /cmd_vel
```

## Astuces et dépannage

- « ### New path with 7 poses » s’affiche à chaque nouveau Path reçu (service /pathService). Si le générateur tourne en boucle, tu verras toujours 7. Arrête le générateur pour suivre la progression waypoint par waypoint.
- Si « ModuleNotFoundError: tf_transformations » apparaît, installe le paquet (voir Pré-requis) et rebuild.
- Par défaut, le planner publie `geometry_msgs/Twist` sur `/cmd_vel`. Si ton contrôleur attend `TwistStamped`, lance avec :
```sh


```bash
ros2 run stage_ros stageros src/stage_ros/world/maze.world
```
```bash
ros2 run local_planner_student local_planner
```

```bash
ros2 service call /goalService local_planner_srvs/srv/LocalGoal "{
  'goal_pose2d': {
    'x': 1.0,
    'y': 1.0,
    'theta': 0.0
  }
}"
```
