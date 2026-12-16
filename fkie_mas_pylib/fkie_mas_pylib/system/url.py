from urllib.parse import urlparse


def equal_uri(url1: str, url2: str) -> bool:
    """
    Compare two URIs after removing trailing slashes.
    """
    return url1.rstrip("/") == url2.rstrip("/")


def get_port(url: str | None) -> int | None:
    """
    Extract the port from the given url.

    :param url: the url to parse
    :return: the port or `None` if the url is empty or invalid
    :see: http://docs.python.org/library/urlparse.html
    """
    if not url:
        return None
    try:
        result = urlparse(url).port
        if result is None:
            parts = url.split(":")
            if len(parts) == 2:
                result = int(parts[1])
    except ValueError:
        # Invalid or out-of-range port (urlparse and int() raise ValueError)
        return None
    return result


def split_uri(uri: str | None) -> tuple[str, str, int] | None:
    """
    Split a URI or address into scheme, address and port.

    The scheme is empty if not provided, the port is -1 if not provided
    or invalid.

    :param uri: some URI or address
    :return: (scheme, hostname, port) or `None` if the uri is empty
    """
    if not uri:
        return None

    scheme: str = ""
    hostname: str | None = None
    port: int | str | None = None

    try:
        parsed = urlparse(uri)
        scheme = parsed.scheme
        hostname = parsed.hostname
        try:
            port = parsed.port
        except ValueError:
            # Invalid or out-of-range port -> treated as "no port"
            port = None
    except ValueError:
        # Malformed URI (e.g. broken IPv6 bracket) -> use manual split below
        pass

    if hostname is None:
        parts = uri.split(":")
        if len(parts) == 2:
            hostname = parts[0]
            port = parts[1]
        elif len(parts) == 3:
            if parts[0] == "SHM":
                hostname = "localhost"
                port = parts[2]
            else:
                # Split if more than one address
                hostname = parts[1].strip("[]")
                port = parts[2]
        elif len(parts) == 4 and parts[1] == "SHM":
            hostname = "localhost"
            port = parts[3]
        else:
            hostname = uri
            port = -1

    port_number = -1
    if port is not None:
        try:
            port_number = int(port)
        except (TypeError, ValueError):
            # Non-numeric port string -> keep -1
            port_number = -1

    return (scheme, hostname, port_number)
