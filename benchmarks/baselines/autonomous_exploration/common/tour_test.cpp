// Link once against each snapshot's C objects and lkh_interface.cpp.
// The five-node asymmetric fixture has one directed optimum of length 5.
#include "shim.hpp"
#include <filesystem>
#include <stdexcept>
int main(int argc,char** argv) {
  namespace fs=std::filesystem;
  if(argc!=2 || !fs::create_directory(argv[1]))return 2;
  fs::current_path(argv[1]);
  std::ofstream cfg("cycle.par");
  cfg<<"PROBLEM_FILE = ./cycle.tsp\nGAIN23 = NO\nOUTPUT_TOUR_FILE = ./cycle.tour\nRUNS = 1\n";
  cfg.close();
  std::ofstream tsp("cycle.tsp");
  tsp<<"NAME : cycle\nTYPE : ATSP\nDIMENSION : 5\nEDGE_WEIGHT_TYPE : EXPLICIT\n"
        "EDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";
  for(int i=0;i<5;i++)for(int j=0;j<5;j++)
    tsp<<(i==j?0:(i+1)%5==j?1:9)<<(j==4?'\n':' ');
  tsp<<"EOF\n";tsp.close();
  for(int run=0;run<1000;run++){
    isolatedSolve("cycle.par");
    std::ifstream in("cycle.tour");std::string s;
    while(std::getline(in,s)&&s!="TOUR_SECTION"){}
    int first,prev,next;
    if(!(in>>first))return 3;
    prev=first;
    for(int j=1;j<5;j++){
      if(!(in>>next)||next!=prev%5+1)return 4;
      prev=next;
    }
    if(first!=prev%5+1)return 5;
  }
  std::cout<<"PASS 1000 isolated directed tours, all length 5\n";
}
