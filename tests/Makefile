# -*- mode: makefile-gmake; -*-
# $Id: Makefile.include 1209 2016-07-01 07:53:57Z wimalopaan $
#
# WMuCpp - Bare Metal C++ 
# Copyright (C) 2016, 2017, 2018 Wilhelm Meier <wilhelm.wm.meier@googlemail.com>
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.
#

targets = 

CXX ?= g++
CPPFLAGS += -Isport_mocks -I../include0
CXXFLAGS += -std=c++23 -O2 -Wall -Wextra

.PHONY: check
check: build/sport-test build/sport-noresponse-test
	./build/sport-test
	./build/sport-noresponse-test

SPORT_HEADERS = ../include0/external/sbus/sport.h ../include0/etl/meta.h \
	../boards/rcmultiswitch/sport_cb.h ../boards/rcsupersimplemultiswitch/sport_cb.h \
	sport_mocks/external/solutions/tick.h sport_mocks/etl/output.h

build/sport-test: sport.cc $(SPORT_HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@

build/sport-noresponse-test: sport.cc $(SPORT_HEADERS)
	mkdir -p build
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) -DSPORT_NORESPONSE $< -o $@
