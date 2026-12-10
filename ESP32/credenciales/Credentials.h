#ifndef CREDENTIALS_H
#define CREDENTIALS_H

// WiFi personal / Hotspot del movil
#define WIFI_SSID               "YOUR_WIFI"
#define WIFI_PASSWORD           "YOUR_PASSWORD"

// Red eduroam URJC
#define EDUROAM_SSID            "eduroam"
#define EAP_ANONYMOUS_IDENTITY  "20220719anonymous@urjc.es"
#define EAP_IDENTITY            "USER@alumnos.urjc.es"
#define EAP_USERNAME            "USER@alumnos.urjc.es"
#define EAP_PASSWORD            "PASSWORD"

// Broker MQTT SETR URJC
#define MQTT_SERVER             "193.147.79.117"
#define MQTT_PORT               21883
#define MQTT_TOPIC "/SETR/2026/15/"

// Equipo
#define TEAM_NAME               "ErNano"
#define TEAM_ID                 "15"
#define MQTT_TOPIC              "/SETR/2026/" TEAM_ID "/"

#endif