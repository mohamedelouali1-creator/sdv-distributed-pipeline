# RÈGLES KUKSA POUR TON PROJET SDV (Synthèse depuis la doc officielle)

Ce fichier est ta référence. À garder dans le workspace pour orienter tes choix.

## 1) Rôle du Databroker (à retenir)
- C'est le cœur du VAL (Vehicle Abstraction Layer).
- **Source unique de vérité** : conserve la *valeur courante* de chaque datapoint VSS. Ne stocke PAS l'historique par défaut.
- **Découplage producteurs/consommateurs** : les "providers/feeders" publient, les "applications" consomment. Ils ne se connaissent pas directement.
- **Modèle VSS** : s'appuie sur COVESA VSS (arborescence hiérarchique).
- **Actuation** : certaines APIs permettent de gérer la "wanted/target value" vs "current/actual value" selon le protocole utilisé.

## 2) Protocoles & API (KUKSA)
- `kuksa.val.v2` : API gRPC recommandée / par défaut dans les versions récentes. Seul protocole qui pourra être développé à l'avenir.
- `kuksa.val.v1` : Déprécié (legacy).
- `sdv.databroker.v1` : Déprécié (legacy).
- VISS v2 : via WebSocket (optionnel, build avec `--features viss` + `--enable-viss`).
- **Règle projet** : On utilisera **kuksa.val.v2 gRPC** pour notre test et notre intégration.

## 3) Terminologie KUKSA/VSS à bien utiliser
- **VSS Server / Databroker** : serveur qui garde l'état courant des signaux VSS et expose les APIs.
- **Data-provider (feeder)** : met à jour la *valeur courante* d'un signal basé sur l'état réel/virtuel du véhicule.
- **Actuation-provider** : réagit aux *demandes cibles* (Set) sur des actionneurs et applique vers le véhicule/simulateur.
- **Consumer/Application** : lit/s'abonne (Get/Subscribe). Peut aussi faire des *Set* pour demander un changement.
- **Datapoint** : instance d'un signal VSS avec sa valeur + métadonnées.
- **Sensor/Actuator/Attribute** (VSS): distinction importante pour savoir si c'est purement observé ou commandable.
- **Target/Wanted vs Current/Actual** : à bien distinguer (demande vs état réel). L'actuation-provider doit publier l'état effectif après exécution.

## 4) Architecture type (système)
- Les providers peuvent être sur le même calculateur ou sur d'autres unités (domain/zones/controllers) et se connecter via réseau (Ethernet) avec gRPC/VISS.
- Un provider peut combiner data-provider + actuation-provider.
- Pour un véhicule avec plusieurs ordinateurs, on peut avoir plusieurs VSS servers synchronisés (moins courant en démo).
- **Notre cas** : 1 HPC central (Ubuntu) avec KUKSA Databroker + passerelle. 4 coprocesseurs = providers (chacun gère son domaine). Applications = consumers.

## 5) Bonnes pratiques pour ce projet
- **Un seul point d'entrée pour les apps** : passer par le Databroker (ne pas connecter apps directement aux coprocesseurs).
- **Passerelle sur HPC** : entre coprocesseurs (gRPC propre) et Databroker (gRPC kuksa.val.v2). Centralise mapping VSS, normalisation, routage.
- **Distinguer demande/réelle** : pour l'actuation (portes, moteur), l'app fait un `Set`, le coprocesseur de domaine applique et republie la valeur réelle.
- **Ne pas stocker l'historique dans le Databroker** : si besoin plus tard, prévoir un service séparé.
- **Utiliser kuksa.val.v2** : API recommandée.
- **Démarrer simple** : 1 flux bout-en-bout (esmini/virtuel -> provider -> Databroker -> app) avant d'ajouter les 4 coprocesseurs.
