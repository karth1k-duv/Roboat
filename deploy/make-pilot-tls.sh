#!/usr/bin/env bash
set -euo pipefail

directory=${1:?TLS destination required}
service_user=${2:?Service user required}
address=${3:?Hotspot address required}
shift 3
export LC_ALL=C
label='[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?'
san="IP:$address"
for name in "$@"; do
    if [[ ${#name} -gt 253 || ! $name =~ ^$label(\.$label)*$ ]]; then
        printf 'Invalid DNS name: %s\n' "$name" >&2
        exit 1
    fi
    san+=",DNS:$name"
done
umask 077
install -d -m 0755 "$directory"

if [[ -e "$directory/pilot.pem" || -e "$directory/roboat-pilot-ca.crt" ]]; then
    test -s "$directory/pilot.pem"
    test -s "$directory/roboat-pilot-ca.crt"
    openssl x509 -in "$directory/pilot.pem" -checkend 0 -noout
    for name in "$@"; do
        openssl verify -CAfile "$directory/roboat-pilot-ca.crt" -verify_hostname "$name" \
            -purpose sslserver "$directory/pilot.pem"
    done
    exit
fi

stage=$(mktemp -d "$directory/.tls.XXXXXX")
trap 'rm -f -- "$stage"/{ca.key,ca.crt,ca.srl,pilot.key,pilot.csr,pilot.crt,pilot.pem,extensions}; rmdir -- "$stage"' EXIT
openssl req -x509 -newkey rsa:3072 -nodes -sha256 -days 3650 \
    -subj '/CN=Roboat Pilot Hotspot CA' \
    -addext 'basicConstraints=critical,CA:TRUE,pathlen:0' \
    -addext 'keyUsage=critical,keyCertSign' \
    -keyout "$stage/ca.key" -out "$stage/ca.crt"
openssl req -new -newkey rsa:2048 -nodes -sha256 -subj "/CN=$address" \
    -keyout "$stage/pilot.key" -out "$stage/pilot.csr"
printf 'basicConstraints=critical,CA:FALSE\nkeyUsage=critical,digitalSignature,keyEncipherment\nextendedKeyUsage=serverAuth\nsubjectAltName=%s\n' \
    "$san" >"$stage/extensions"
openssl x509 -req -sha256 -days 365 -in "$stage/pilot.csr" -CA "$stage/ca.crt" \
    -CAkey "$stage/ca.key" -CAcreateserial -extfile "$stage/extensions" -out "$stage/pilot.crt"
openssl verify -CAfile "$stage/ca.crt" -verify_ip "$address" -purpose sslserver "$stage/pilot.crt"
for name in "$@"; do
    openssl verify -CAfile "$stage/ca.crt" -verify_hostname "$name" -purpose sslserver "$stage/pilot.crt"
done
cat "$stage/pilot.crt" "$stage/pilot.key" >"$stage/pilot.pem"
chown "$service_user" "$stage/pilot.pem"
chmod 0644 "$stage/ca.crt"
mv "$stage/ca.crt" "$directory/roboat-pilot-ca.crt"
mv "$stage/pilot.pem" "$directory/pilot.pem"
