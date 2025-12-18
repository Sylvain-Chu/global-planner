__author__ = 'Jacques saraydaryan'

# Import de la classe parent abstraite pour les algorithmes de chemin court
from global_planner_short_path_student.ShortPathMethods.AbstractShortPath import AbstractShortPath
# Import pour les marqueurs de visualisation RViz
from visualization_msgs.msg import MarkerArray
# Import pour les fonctions mathématiques (pas utilisé ici mais souvent nécessaire)
import math
# Import pour ROS 2 Python
import rclpy
# Import pour la priority queue (tas binaire) utilisée dans Dijkstra
import heapq
# Import pour les délais d'attente dans la visualisation
import time


# import sys
# sys.path.append('../')


class Dijkstra(AbstractShortPath):
    # Constante : temps d'attente en secondes entre chaque itération pour la visualisation
    SLEEP_TIME_BEFORE_NEXT_ITERATION = 0.01
    
    def __init__(self):
        # Constructeur simple : pas d'initialisation spécifique nécessaire
        # La classe parent AbstractShortPath gère les paramètres de base
        pass


    def goto(self, source, target, matrix, pub_marker, marker_container):
        # Fonction principale : calcule le chemin optimal de source vers target
        # source : position de départ du robot {'x': x_pos, 'y': y_pos}
        # target : position d'arrivée souhaitée {'x': x_pos, 'y': y_pos}  
        # matrix : carte 2D avec obstacles (valeur -100 pour obstacle)
        # pub_marker : publisher ROS pour envoyer les marqueurs de visualisation
        # marker_container : conteneur pour stocker les marqueurs visuels
        
        # Log de démarrage avec les coordonnées de départ et d'arrivée
        self.logger.info(f'[Dijkstra] Start Processing from ({source["x"]}, {source["y"]}) to ({target["x"]}, {target["y"]})')
        
        # Dictionnaire pour stocker les prédécesseurs de chaque nœud (format requis par le système)
        # Clé : "x_y", Valeur : "parent_x_parent_y" ou None pour le nœud de départ
        prev = {}
        
        # === INITIALISATION DE L'ALGORITHME DIJKSTRA ===
        # Récupération des dimensions de la map
        rows = len(matrix)        # Nombre de lignes 
        cols = len(matrix[0])     # Nombre de colonnes
        
        # Priority queue où l'on explore les nœuds par ordre de distance croissante
        # Format suivant : (distance, x, y) - heapq trie automatiquement par le premier élément
        pq = []
        # Ajout du nœud de départ (distance 0 car c'est le départ)
        heapq.heappush(pq, (0, source['x'], source['y']))
        
        # Dictionnaire pour stocker la distance minimale vers chaque nœud visité
        # Clé : "x_y", Valeur : distance minimale depuis la source
        distances = {}
        # Distance de la source vers elle-même = 0
        distances[str(source['x']) + '_' + str(source['y'])] = 0
        
        # Ensemble (set) pour marquer les nœuds déjà traités (évite les retraitements)
        visited = set()
        
        # Définition des 4 directions possibles
        directions = [(1, 0),   # Droite
                     (0, 1),   # Haut  
                     (-1, 0),  # Gauche
                     (0, -1)]  # Bas
        
        # Compteur d'itérations
        iteration_count = 0
        
        while pq:  # Tant qu'il y a des nœuds à explorer
            
            # Extraction du nœud avec la plus petite distance (propriété du tas binaire)
            current_dist, x, y = heapq.heappop(pq)
            # Création de la clé unique pour ce nœud (format "x_y")
            current_key = str(x) + '_' + str(y)
            
            # Vérification si ce nœud a déjà été traité avec une meilleure distance
            if current_key in visited:
                continue  # Passe au nœud suivant
                
            # Marquer le nœud actuel comme visité (définitivement traité)
            visited.add(current_key)

            iteration_count += 1
            
            # Marquage bleu pour le nœud exploré
            current_node = {'x': x, 'y': y}
            self.createClosedMarkerPt(current_node, marker_container)
            
            # On vérifie si on a atteint la cible
            if x == target['x'] and y == target['y']:
                # Log de succès avec le nombre d'itérations
                self.logger.info(f'[Dijkstra] Target reached! Iterations: {iteration_count}')
                break
            
            # On explore les voisins : boucle sur les 4 directions possibles
            for dx, dy in directions:
                # Calcul des coordonnées du voisin
                next_x = x + dx      # Nouvelle position x
                next_y = y + dy      # Nouvelle position y
                # Création de la clé unique pour ce voisin
                next_key = str(next_x) + '_' + str(next_y)
                
                # Vérification des limites de la carte (bounds checking)
                if next_x < 0 or next_x >= cols or next_y < 0 or next_y >= rows:
                    continue  # Voisin hors limites, passer au suivant
                
                # Vérification si c'est un obstacle
                if matrix[next_y][next_x] == self.MAP_OBSTACLE_VALUE:
                    continue  # Voisin est un obstacle, passer au suivant
                
                # Vérification si déjà visité (définitivement traité)
                if next_key in visited:
                    continue  # Voisin déjà traité, passer au suivant
                
                # Calcul de la nouvelle distance (+1 cout uniforme)
                new_distance = current_dist + 1
                
                # Si on a trouvé un chemin plus court vers ce voisin
                if next_key not in distances or new_distance < distances[next_key]:
                    # Mettre à jour la distance minimale vers ce voisin
                    distances[next_key] = new_distance
                    # Enregistrer le prédécesseur pour reconstruire le chemin
                    prev[next_key] = current_key
                    # Ajouter le voisin à la priority queue pour exploration future
                    heapq.heappush(pq, (new_distance, next_x, next_y))
                    
                    # Création d'un marqueur visuel vert pour le nœud frontière
                    next_node = {'x': next_x, 'y': next_y}  # Format dict requis
                    self.createFontierUnitMarkerPt(next_node, marker_container)
            
            # Publication des marqueurs visuels vers RViz pour la visualisation en temps réel
            pub_marker.publish(marker_container)
        
        # Publication finale des marqueurs
        pub_marker.publish(marker_container)
        self.logger.info(f'[Dijkstra] Algorithm completed. Total iterations: {iteration_count}')
        
        return prev
