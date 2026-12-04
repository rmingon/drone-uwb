#pragma once

void link_start(void);

struct cJSON;
void link_send(const char *type, struct cJSON *data);
