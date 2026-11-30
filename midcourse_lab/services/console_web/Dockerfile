FROM nginx:1.27-alpine

COPY index.html app.js styles.css /usr/share/nginx/html/
COPY nginx.conf.template /etc/nginx/templates/default.conf.template
EXPOSE 8080
