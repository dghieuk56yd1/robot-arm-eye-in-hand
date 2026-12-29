// what the MCPWM unit does, as its documentation says: length taken over at the start of a pulse, actions at events
#include "Arduino.h"
#include <driver/mcpwm_prelude.h>
#include <vector>
struct mcpwm_timer_t{ uint32_t period=0,res=0; bool en=false,run=false; uint32_t zero=0; }; struct mcpwm_cmpr_t; struct mcpwm_gen_t;
struct mcpwm_oper_t{ mcpwm_timer_t*t=0; std::vector<mcpwm_cmpr_t*>c; std::vector<mcpwm_gen_t*>g; }; struct mcpwm_cmpr_t{ mcpwm_oper_t*o; uint32_t shadow=0,active=0; bool tez; bool fired=true; };
struct mcpwm_gen_t{ mcpwm_oper_t*o; int pin; int empty=-1; mcpwm_cmpr_t*c=0; int cact=-1; int level=0; uint32_t rise=0; };
static std::vector<mcpwm_oper_t*> O; static std::vector<mcpwm_timer_t*> TT; void on_pulse(int pin,uint32_t start,uint32_t len);
static void act(mcpwm_gen_t*g,int a,uint32_t t){ int l=a==MCPWM_GEN_ACTION_HIGH?1:a==MCPWM_GEN_ACTION_LOW?0:g->level; if(l&&!g->level) g->rise=t; if(!l&&g->level) on_pulse(g->pin,g->rise,t-g->rise); g->level=l; }
void hw(uint32_t from,uint32_t to){ for(uint32_t t=from+1;t<=to;++t) for(auto o:O){ auto m=o->t; if(!m||!m->run) continue; uint32_t n=(t-m->zero)%m->period; if(n==0) for(auto c:o->c) if(c->tez) c->active=c->shadow;
  for(auto g:o->g){ if(n==0&&g->empty>=0) act(g,g->empty,t); if(g->c&&n==g->c->active) act(g,g->cact,t);} } }
extern "C" {
esp_err_t mcpwm_new_timer(const mcpwm_timer_config_t*c,mcpwm_timer_handle_t*r){ if(c->count_mode!=MCPWM_TIMER_COUNT_MODE_UP||c->period_ticks>65535||80000000%c->resolution_hz||80000000/c->resolution_hz>256) return -1; auto t=new mcpwm_timer_t; t->period=c->period_ticks; t->res=c->resolution_hz; if(t->res!=1000000) return -2; TT.push_back(t); *r=t; return TT.size()>3?-3:0; }
esp_err_t mcpwm_new_operator(const mcpwm_operator_config_t*,mcpwm_oper_handle_t*r){ auto o=new mcpwm_oper_t; O.push_back(o); *r=o; return O.size()>3?-3:0; }
esp_err_t mcpwm_operator_connect_timer(mcpwm_oper_handle_t o,mcpwm_timer_handle_t t){ o->t=t; return 0; }
esp_err_t mcpwm_new_comparator(mcpwm_oper_handle_t o,const mcpwm_comparator_config_t*c,mcpwm_cmpr_handle_t*r){ if(o->c.size()>=2) return -3; auto k=new mcpwm_cmpr_t; k->o=o; k->tez=c->flags.update_cmp_on_tez; o->c.push_back(k); *r=k; return 0; }
esp_err_t mcpwm_new_generator(mcpwm_oper_handle_t o,const mcpwm_generator_config_t*c,mcpwm_gen_handle_t*r){ if(o->g.size()>=2) return -3; auto g=new mcpwm_gen_t; g->o=o; g->pin=c->gen_gpio_num; o->g.push_back(g); *r=g; return 0; }
esp_err_t mcpwm_generator_set_action_on_timer_event(mcpwm_gen_handle_t g,mcpwm_gen_timer_event_action_t a){ if(!g->o->t||a.event!=MCPWM_TIMER_EVENT_EMPTY) return -1; g->empty=a.action; return 0; }
esp_err_t mcpwm_generator_set_action_on_compare_event(mcpwm_gen_handle_t g,mcpwm_gen_compare_event_action_t a){ g->c=a.comparator; g->cact=a.action; return 0; }
esp_err_t mcpwm_comparator_set_compare_value(mcpwm_cmpr_handle_t c,uint32_t v){ if(!c->o->t||v>c->o->t->period) return -1; c->shadow=v; return 0; }
esp_err_t mcpwm_timer_enable(mcpwm_timer_handle_t t){ t->en=true; return 0; }
esp_err_t mcpwm_timer_start_stop(mcpwm_timer_handle_t t,mcpwm_timer_start_stop_cmd_t){ if(!t->en) return -1; t->run=true; t->zero=FAKE_US; return 0; }
}
