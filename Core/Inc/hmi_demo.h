/*
 * hmi_demo.h - Programme de test de la Mission 3, sans capteurs ni vote.
 *
 * Fait défiler toutes les situations que l'écran doit savoir afficher
 * (une toutes les 4 s) et réagit au bouton B1 comme le fera l'application.
 *
 * Dans main.c, zones USER CODE :
 *   Includes : #include "hmi_demo.h"
 *   2        : hmi_demo_init();
 *   3        : hmi_demo_loop();      (dans le while(1))
 * À retirer quand l'application complète sera intégrée.
 */
#ifndef HMI_DEMO_H
#define HMI_DEMO_H

void hmi_demo_init(void);
void hmi_demo_loop(void);

#endif /* HMI_DEMO_H */
