// Guardas de inclusion: evitan que el compilador incluya este archivo mas de una vez
#ifndef CREDENTIALS_H
#define CREDENTIALS_H

// WiFi personal / Hotspot del movil
#define WIFI_SSID "YOUR_WIFI"                     // Nombre de la red personal
#define WIFI_PASSWORD "YOUR_PASSWORD"             // Contraseña de la red personal

// Red eduroam URJC
#define EDUROAM_SSID "eduroam"                    // Nombre estandar de la red institucional
#define EAP_IDENTITY "USER@alumnos.urjc.es"       // Identidad EAP del usuario
#define EAP_USERNAME "USER@alumnos.urjc.es"       // Usuario de autenticacion PEAP
#define EAP_PASSWORD "PASSWORD"                   // Contraseña de la cuenta institucional

// Broker MQTT SETR URJC
#define MQTT_SERVER "193.147.79.117"              // IP del servidor MQTT de la asignatura
#define MQTT_PORT 21883                           // Puerto TCP del broker MQTT
#define MQTT_TOPIC "/SETR/2026/15/"               // Topic asignado al equipo para publicar eventos

#endif