// g++ -std=c++17 -I.. test_turn_query.cpp -o t && ./t ../../uploads/ped_locomotion.mmdb
#include "mm_database.h"
int main(int argc,char**argv){
  mmdb::Database db; const char* e=""; if(!db.Load(argv[1],&e)){printf("load fail %s\n",e);return 1;}
  printf("clips=%zu turn candidates=%zu\n",db.clips.size(),db.turns.size());
  for(auto&t:db.turns) printf("  %s total yaw %.1f deg dur %.2f\n",db.clips[t.clip].name,t.yaw*57.2958f,t.duration);
  float tests[]={-180,180,-100,-170,-360,-20,-45};
  for(float d:tests) for(int rv=0;rv<2;++rv){ int c;bool r;float y;
    bool ok=db.QueryTurn(d/57.2958f,rv,0.52f,c,r,y);
    printf("needed %6.0f allowRev=%d -> %s",d,rv,ok?db.clips[c].name:"(procedural)"); if(ok)printf(" reversed=%d yaw=%.0f",r,y*57.2958f); printf("\n");}
}
