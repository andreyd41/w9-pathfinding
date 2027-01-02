FLAGS = -std=c++20 -Wall
EXE = test
SRC = *.cpp

all: $(EXE)

$(EXE): $(SRC)
	g++ -g $(FLAGS) -o $(EXE) $(SRC)
     
clean:
	rm -rf $(EXE) *.o *.d
