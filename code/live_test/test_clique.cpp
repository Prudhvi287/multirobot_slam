#include "cslam_new_inc/max_clique.h"
#include <iostream>
#include <random>
int main(){ std::mt19937 g(1); int bad=0;
  for(int t=0;t<300;t++){ int n=1+g()%30; double p=(g()%100)/100.0;
    std::vector<std::vector<char>> a(n,std::vector<char>(n,0));
    for(int i=0;i<n;i++)for(int j=i+1;j<n;j++) if((g()%1000)/1000.0<p) a[i][j]=a[j][i]=1;
    auto c=cslam::closure_filter::max_clique(a);
    for(size_t i=0;i<c.size();i++)for(size_t j=i+1;j<c.size();j++) if(!a[c[i]][c[j]]) bad++;
    std::cout<<n<<" "<<p<<" "<<c.size()<<" ";
    for(int i=0;i<n;i++)for(int j=i+1;j<n;j++) if(a[i][j]) std::cout<<i<<"-"<<j<<",";
    std::cout<<"\n"; }
  std::cerr<<"invalid cliques: "<<bad<<"\n"; }
