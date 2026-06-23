#!/bin/bash
pushd cd-config-generation/nodejs/ && \
    pnpm install && \
    popd && \
    pushd robot-assets/ && \
    pnpm install &&\
    popd
