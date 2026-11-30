FROM ubuntu:22.04

ARG ZENOH_DEBIAN_SHA256=0025546d81164a2c0747642e28f031bd237289d0c1bdb1ccc0d262c06376ecf5

COPY zenoh.zip /tmp/zenoh.zip

RUN apt-get update \
    && apt-get install --yes --no-install-recommends ca-certificates unzip \
    && rm -rf /var/lib/apt/lists/* \
    && echo "${ZENOH_DEBIAN_SHA256}  /tmp/zenoh.zip" | sha256sum --check --strict \
    && unzip -j /tmp/zenoh.zip 'zenohd_1.10.0_amd64.deb' -d /tmp \
    && dpkg -i /tmp/zenohd_1.10.0_amd64.deb \
    && rm /tmp/zenoh.zip

ENTRYPOINT ["zenohd"]
